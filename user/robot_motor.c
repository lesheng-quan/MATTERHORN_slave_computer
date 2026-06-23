/**
 * @file    robot_motor.c
 * @brief   四足机器人12电机CAN收发函数库实现
 * @details 基于MW电机SDK协议
 *          运行流程:
 *          1. 上位机通过UART1发送一条腿的控制命令
 *          2. UART1中断接收并解析数据
 *          3. 按优先级(编号越小优先级越高)通过对应CAN接口发送
 *          4. 主循环中接收电机CAN反馈, 通过UART1发送给上位机
 */

#include "robot_motor.h"
#include <string.h>

/* ======================== 电机映射表 ======================== */
/*  编号1-3:  左前腿 FL, CAN1 nodeId 0-2
 *  编号4-6:  右前腿 FR, CAN1 nodeId 3-5
 *  编号7-9:  左后腿 RL, CAN2 nodeId 0-2
 *  编号10-12: 右后腿 RR, CAN2 nodeId 3-5
 */
static const MotorMapEntry motorMap[MOTOR_TOTAL_NUM] = {
    /* motorId, busId, nodeId, leg,    joint          */
    {  1,  1,  0,  LEG_FL,  LEG_JOINT_HIP   },  // 左前-髋
    {  2,  1,  1,  LEG_FL,  LEG_JOINT_THIGH },  // 左前-大腿
    {  3,  1,  2,  LEG_FL,  LEG_JOINT_SHANK },  // 左前-小腿
    {  4,  1,  3,  LEG_FR,  LEG_JOINT_HIP   },  // 右前-髋
    {  5,  1,  4,  LEG_FR,  LEG_JOINT_THIGH },  // 右前-大腿
    {  6,  1,  5,  LEG_FR,  LEG_JOINT_SHANK },  // 右前-小腿
    {  7,  2,  0,  LEG_RL,  LEG_JOINT_HIP   },  // 左后-髋
    {  8,  2,  1,  LEG_RL,  LEG_JOINT_THIGH },  // 左后-大腿
    {  9,  2,  2,  LEG_RL,  LEG_JOINT_SHANK },  // 左后-小腿
    { 10,  2,  3,  LEG_RR,  LEG_JOINT_HIP   },  // 右后-髋
    { 11,  2,  4,  LEG_RR,  LEG_JOINT_THIGH },  // 右后-大腿
    { 12,  2,  5,  LEG_RR,  LEG_JOINT_SHANK },  // 右后-小腿
};

/* 每条腿的电机编号起始索引 (0-based) */
static const uint8_t legMotorStart[LEG_NUM] = {0, 3, 6, 9};

/* ======================== 电机SDK数据 ======================== */
static MW_MOTOR_DATA motorDataArr[MOTOR_TOTAL_NUM];
static MW_MOTOR_ACCESS_INFO motorAccessArr[MOTOR_TOTAL_NUM];

/* 反馈数据 */
static RobotMotorFeedback feedback;

/* ======================== CAN发送函数 ======================== */
static void CAN1_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    (void)busId;
    (void)dataSize;
    while (!((hcan1.Instance->TSR & CAN_TSR_TME0) &&
             (hcan1.Instance->TSR & CAN_TSR_TME1) &&
             (hcan1.Instance->TSR & CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan1, canId, data);
}

/* CAN2 is always enabled */
static void CAN2_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    (void)busId;
    (void)dataSize;
    while (!((hcan2.Instance->TSR & CAN_TSR_TME0) &&
             (hcan2.Instance->TSR & CAN_TSR_TME1) &&
             (hcan2.Instance->TSR & CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan2, canId, data);
}

/* 电机状态通知回调(空实现, 用户可扩展) */
static void MotorNotifyCallback(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    (void)busId;
    (void)nodeId;
    (void)cmdId;
}

/* ======================== UART接收解析 ======================== */
#define UART_RX_BUF_SIZE    128

typedef enum {
    PARSE_IDLE = 0,
    PARSE_HEADER_1,
    PARSE_HEADER_2,
    PARSE_DATA,
    PARSE_TAIL_1,
    PARSE_TAIL_2
} UartParseState;

static UartParseState parseState = PARSE_IDLE;
static uint8_t parseBuf[UART_RX_BUF_SIZE];
static uint16_t parseIdx = 0;
static uint8_t uartRxByte;

/* ======================== UART发送缓冲 ======================== */
#define UART_TX_BUF_SIZE    256
static uint8_t uartTxBuf[UART_TX_BUF_SIZE];

/* ======================== 内部函数声明 ======================== */
static void ProcessUartFrame(uint8_t *frame, uint16_t len);
static void SendMotorCmd(uint8_t motorIndex, RobotCtrlMode mode,
                         PositionCmd *pos, TorqueCmd *torque, MITCmd *mit);
static void UpdateFeedbackFromSDK(void);
static void UartSendFrame(uint8_t *data, uint16_t len);

/* ======================== 初始化 ======================== */
void RobotMotor_Init(void) {
    /* 初始化CAN滤波器 */
    CanFilter_Init(&hcan1);
    CanFilter_Init(&hcan2);

    /* 注册12个电机 */
    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        motorAccessArr[i].busId = motorMap[i].busId;
        motorAccessArr[i].nodeId = motorMap[i].nodeId;
        motorAccessArr[i].motorData = &motorDataArr[i];
        motorAccessArr[i].notifier = MotorNotifyCallback;

        if (motorMap[i].busId == 1) {
            motorAccessArr[i].sender = CAN1_Send;
        }
        else {
            motorAccessArr[i].sender = CAN2_Send;
        }

        MWRegisterMotor(motorAccessArr[i]);
    }

    /* 启动CAN接收中断 */
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

    /* 启动UART接收 */
    HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);

    /* 清零反馈数据 */
    memset(&feedback, 0, sizeof(feedback));
}

/* ======================== UART接收处理 ======================== */
void RobotMotor_UartRxHandler(uint8_t byte) {
    switch (parseState) {
    case PARSE_IDLE:
        if (byte == UART_FRAME_HEADER_0) {
            parseIdx = 0;
            parseBuf[parseIdx++] = byte;
            parseState = PARSE_HEADER_2;
        }
        break;

    case PARSE_HEADER_2:
        if (byte == UART_FRAME_HEADER_1) {
            parseBuf[parseIdx++] = byte;
            parseState = PARSE_DATA;
        } else {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_DATA:
        if (parseIdx < UART_RX_BUF_SIZE) {
            parseBuf[parseIdx++] = byte;
        }
        /* 检查帧尾第一字节 */
        if (byte == UART_FRAME_TAIL_0 && parseIdx >= 6) {
            parseState = PARSE_TAIL_1;
        }
        /* 超长帧保护 */
        if (parseIdx >= UART_RX_BUF_SIZE) {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_TAIL_1:
        if (byte == UART_FRAME_TAIL_1) {
            parseBuf[parseIdx++] = byte;
            /* 完整帧, 交给处理函数 */
            ProcessUartFrame(parseBuf, parseIdx);
        }
        parseState = PARSE_IDLE;
        break;

    default:
        parseState = PARSE_IDLE;
        break;
    }
}

/* ======================== UART帧解析与CAN发送 ======================== */
static void ProcessUartFrame(uint8_t *frame, uint16_t len) {
    /* 最小帧: 帧头(2)+类型(1)+腿ID(1)+帧尾(2) = 6字节 */
    if (len < 6) return;
    if (frame[0] != UART_FRAME_HEADER_0 || frame[1] != UART_FRAME_HEADER_1) return;
    if (frame[len - 2] != UART_FRAME_TAIL_0 || frame[len - 1] != UART_FRAME_TAIL_1) return;

    uint8_t cmdType = frame[2];
    uint8_t legId   = frame[3];
    if (legId >= LEG_NUM) return;

    LegCtrlCmd legCmd;
    legCmd.leg = (LegID)legId;
    uint8_t startIdx = legMotorStart[legId];

    switch (cmdType) {
    case UART_CMD_POSITION: {
        /* 帧头(2)+类型(1)+腿ID(1)+3*(位置4+速度前馈2+力矩前馈2)+帧尾(2) = 28字节 */
        legCmd.ctrlMode = ROBOT_CTRL_POSITION;
        uint16_t offset = 4;
        for (int j = 0; j < LEG_MOTOR_NUM && offset + 8 <= len - 2; j++) {
            memcpy(&legCmd.pos[j].pos,      &frame[offset], 4); offset += 4;
            memcpy(&legCmd.pos[j].velFF,    &frame[offset], 2); offset += 2;
            memcpy(&legCmd.pos[j].torqueFF, &frame[offset], 2); offset += 2;
        }
        RobotMotor_SendLegCmd(&legCmd);
        break;
    }

    case UART_CMD_TORQUE: {
        /* 帧头(2)+类型(1)+腿ID(1)+3*力矩(4)+帧尾(2) = 18字节 */
        legCmd.ctrlMode = ROBOT_CTRL_TORQUE;
        uint16_t offset = 4;
        for (int j = 0; j < LEG_MOTOR_NUM && offset + 4 <= len - 2; j++) {
            memcpy(&legCmd.torque[j].torque, &frame[offset], 4); offset += 4;
        }
        RobotMotor_SendLegCmd(&legCmd);
        break;
    }

    case UART_CMD_MIT: {
        /* 帧头(2)+类型(1)+腿ID(1)+3*(位置4+速度4+Kp4+Kd4+力矩4)+帧尾(2) = 62字节 */
        legCmd.ctrlMode = ROBOT_CTRL_MIT;
        uint16_t offset = 4;
        for (int j = 0; j < LEG_MOTOR_NUM && offset + 20 <= len - 2; j++) {
            memcpy(&legCmd.mit[j].pos,     &frame[offset], 4); offset += 4;
            memcpy(&legCmd.mit[j].vel,     &frame[offset], 4); offset += 4;
            memcpy(&legCmd.mit[j].kp,      &frame[offset], 4); offset += 4;
            memcpy(&legCmd.mit[j].kd,      &frame[offset], 4); offset += 4;
            memcpy(&legCmd.mit[j].torque,  &frame[offset], 4); offset += 4;
        }
        RobotMotor_SendLegCmd(&legCmd);
        break;
    }

    case UART_CMD_ENABLE:
        RobotMotor_EnableLeg((LegID)legId);
        break;

    case UART_CMD_DISABLE:
        RobotMotor_DisableLeg((LegID)legId);
        break;

    case UART_CMD_CLEAR_ERROR:
        RobotMotor_ClearLegErrors((LegID)legId);
        break;

    case UART_CMD_SET_MODE: {
        /* 帧头(2)+类型(1)+腿ID(1)+ctrlMode(1)+inputMode(1)+帧尾(2) = 8字节 */
        if (len < 8) break;
        MW_CONTROL_MODE ctrlMode = (MW_CONTROL_MODE)frame[4];
        MW_INPUT_MODE inputMode  = (MW_INPUT_MODE)frame[5];
        for (int j = 0; j < LEG_MOTOR_NUM; j++) {
            uint8_t idx = startIdx + j;
            MWSetControllerMode(motorMap[idx].busId, motorMap[idx].nodeId,
                                ctrlMode, inputMode);
        }
        break;
    }

    default:
        break;
    }
}

/* ======================== 单个电机CAN发送 ======================== */
static void SendMotorCmd(uint8_t motorIndex, RobotCtrlMode mode,
                         PositionCmd *pos, TorqueCmd *torque, MITCmd *mit) {
    if (motorIndex >= MOTOR_TOTAL_NUM) return;
    uint8_t busId  = motorMap[motorIndex].busId;
    uint8_t nodeId = motorMap[motorIndex].nodeId;

    switch (mode) {
    case ROBOT_CTRL_POSITION:
        MWPosControl(busId, nodeId, pos->pos, pos->velFF, pos->torqueFF);
        break;

    case ROBOT_CTRL_TORQUE:
        MWTorqueControl(busId, nodeId, torque->torque);
        break;

    case ROBOT_CTRL_MIT: {
        MW_MIT_CTRL mwMit;
        mwMit.pos    = mit->pos;
        mwMit.vel    = mit->vel;
        mwMit.kp     = mit->kp;
        mwMit.kd     = mit->kd;
        mwMit.torque = mit->torque;
        MWMitControl(busId, nodeId, &mwMit);
        break;
    }

    default:
        break;
    }
}

/* ======================== 按优先级发送整条腿命令 ======================== */
void RobotMotor_SendLegCmd(LegCtrlCmd *cmd) {
    if (cmd == NULL) return;
    if (cmd->leg >= LEG_NUM) return;

    uint8_t startIdx = legMotorStart[cmd->leg];

    /* 按编号从小到大发送(编号越小优先级越高) */
    for (int j = 0; j < LEG_MOTOR_NUM; j++) {
        uint8_t idx = startIdx + j;
        switch (cmd->ctrlMode) {
        case ROBOT_CTRL_POSITION:
            SendMotorCmd(idx, ROBOT_CTRL_POSITION, &cmd->pos[j], NULL, NULL);
            break;
        case ROBOT_CTRL_TORQUE:
            SendMotorCmd(idx, ROBOT_CTRL_TORQUE, NULL, &cmd->torque[j], NULL);
            break;
        case ROBOT_CTRL_MIT:
            SendMotorCmd(idx, ROBOT_CTRL_MIT, NULL, NULL, &cmd->mit[j]);
            break;
        default:
            break;
        }
    }
}

/* ======================== 使能/失能/清除错误 ======================== */
void RobotMotor_EnableLeg(LegID leg) {
    if (leg >= LEG_NUM) return;
    uint8_t startIdx = legMotorStart[leg];
    for (int j = 0; j < LEG_MOTOR_NUM; j++) {
        uint8_t idx = startIdx + j;
        MWSetAxisState(motorMap[idx].busId, motorMap[idx].nodeId,
                       MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    }
}

void RobotMotor_DisableLeg(LegID leg) {
    if (leg >= LEG_NUM) return;
    uint8_t startIdx = legMotorStart[leg];
    for (int j = 0; j < LEG_MOTOR_NUM; j++) {
        uint8_t idx = startIdx + j;
        MWSetAxisState(motorMap[idx].busId, motorMap[idx].nodeId,
                       MW_AXIS_STATE_IDLE);
    }
}

void RobotMotor_ClearLegErrors(LegID leg) {
    if (leg >= LEG_NUM) return;
    uint8_t startIdx = legMotorStart[leg];
    for (int j = 0; j < LEG_MOTOR_NUM; j++) {
        uint8_t idx = startIdx + j;
        MWClearErrors(motorMap[idx].busId, motorMap[idx].nodeId);
    }
}

/* ======================== CAN接收回调 ======================== */
void RobotMotor_CAN1RxCallback(CAN_HandleTypeDef *hcan) {
    uint8_t buf[8];
    if (hcan->Instance == CAN1) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, buf);
        MWReceiver(1, canId, buf);
    }
}

void RobotMotor_CAN2RxCallback(CAN_HandleTypeDef *hcan) {
    uint8_t buf[8];
    if (hcan->Instance == CAN2) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, buf);
        MWReceiver(2, canId, buf);
    }
}

/* ======================== 从SDK数据更新反馈结构 ======================== */
static void UpdateFeedbackFromSDK(void) {
    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        /* 编码器数据 */
        feedback.encoder[i].posEstimate = motorDataArr[i].encoderEstimates.encoderPosEstimate;
        feedback.encoder[i].velEstimate = motorDataArr[i].encoderEstimates.encoderVelEstimate;

        /* 心跳数据 */
        feedback.heartbeat[i].axisError    = motorDataArr[i].heartBeat.ErrorStatus.axisError;
        feedback.heartbeat[i].currentState = motorDataArr[i].heartBeat.currentState;
        feedback.heartbeat[i].errorFlags   = (motorDataArr[i].heartBeat.ErrorStatus.motorErrorFlag) |
                                             (motorDataArr[i].heartBeat.ErrorStatus.encoderErrorFlag << 1) |
                                             (motorDataArr[i].heartBeat.ErrorStatus.controllerErrorFlag << 2) |
                                             (motorDataArr[i].heartBeat.ErrorStatus.ErrorFlag << 3);
        feedback.heartbeat[i].life         = motorDataArr[i].heartBeat.life;

        /* MIT反馈数据 */
        feedback.mit[i].pos    = (float)motorDataArr[i].motorMIT.pos;
        feedback.mit[i].vel    = (float)motorDataArr[i].motorMIT.vel;
        feedback.mit[i].torque = (float)motorDataArr[i].motorMIT.torque;
    }
}

/* ======================== UART发送辅助 ======================== */
static void UartSendFrame(uint8_t *data, uint16_t len) {
    HAL_UART_Transmit(&huart1, data, len, 100);
}

/* ======================== 主循环: 发送反馈给上位机 ======================== */
void RobotMotor_SendFeedback(void) {
    UpdateFeedbackFromSDK();

    /* ---- 发送编码器反馈 ---- */
    /* 帧头(2)+类型(1)+数据(12*8)+帧尾(2) = 100字节 */
    uint16_t idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FEEDBACK_ENCODER;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        memcpy(&uartTxBuf[idx], &feedback.encoder[i].posEstimate, 4); idx += 4;
        memcpy(&uartTxBuf[idx], &feedback.encoder[i].velEstimate, 4); idx += 4;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendFrame(uartTxBuf, idx);

    /* ---- 发送心跳反馈 ---- */
    /* 帧头(2)+类型(1)+数据(12*7)+帧尾(2) = 89字节 */
    idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FEEDBACK_HEARTBEAT;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        memcpy(&uartTxBuf[idx], &feedback.heartbeat[i].axisError, 4); idx += 4;
        uartTxBuf[idx++] = feedback.heartbeat[i].currentState;
        uartTxBuf[idx++] = feedback.heartbeat[i].errorFlags;
        uartTxBuf[idx++] = feedback.heartbeat[i].life;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendFrame(uartTxBuf, idx);

    /* ---- 发送MIT反馈 ---- */
    /* 帧头(2)+类型(1)+数据(12*12)+帧尾(2) = 149字节 */
    idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FEEDBACK_MIT;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        memcpy(&uartTxBuf[idx], &feedback.mit[i].pos, 4);    idx += 4;
        memcpy(&uartTxBuf[idx], &feedback.mit[i].vel, 4);    idx += 4;
        memcpy(&uartTxBuf[idx], &feedback.mit[i].torque, 4); idx += 4;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendFrame(uartTxBuf, idx);
}

/* ======================== 查询接口 ======================== */
const MotorMapEntry* RobotMotor_GetMotorMap(uint8_t motorId) {
    if (motorId < 1 || motorId > MOTOR_TOTAL_NUM) return NULL;
    return &motorMap[motorId - 1];
}

const RobotMotorFeedback* RobotMotor_GetFeedback(void) {
    return &feedback;
}

/* ======================== HAL回调覆写 ======================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        RobotMotor_UartRxHandler(uartRxByte);
        HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    RobotMotor_CAN1RxCallback(hcan);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    RobotMotor_CAN2RxCallback(hcan);
}

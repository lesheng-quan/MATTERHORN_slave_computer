/**
 * @file    MotorControl.c
 * @brief   电机控制模块实现
 * @details 通过UART1接收电机控制命令，并通过CAN1/CAN2发送给12个电机
 */

#include "MotorControl.h"
#include <string.h>
#include <stdlib.h>

/* UART接收缓冲区 */
#define UART_RX_BUF_SIZE    256
static uint8_t uartRxBuf[UART_RX_BUF_SIZE];
static uint8_t uartRxByte;
static uint16_t uartRxIndex = 0;

/* 命令解析状态 */
typedef enum {
    PARSE_STATE_IDLE = 0,
    PARSE_STATE_HEADER,
    PARSE_STATE_DATA,
    PARSE_STATE_TAIL
} ParseState;

static ParseState parseState = PARSE_STATE_IDLE;
static uint8_t parseBuf[128];
static uint16_t parseIndex = 0;

/* 命令帧头和帧尾 */
#define CMD_HEADER   0xAA
#define CMD_TAIL     0x55

/* 命令类型定义 */
#define CMD_TYPE_SET_NAME      0x01    // 设置电机名称
#define CMD_TYPE_SPEED         0x02    // 速度控制
#define CMD_TYPE_TORQUE        0x03    // 力矩控制
#define CMD_TYPE_POSITION      0x04    // 位置控制
#define CMD_TYPE_MIT           0x05    // MIT控制

/* CAN2句柄 (需要用户在main.c中初始化) */
#ifdef CAN2
extern CAN_HandleTypeDef hcan2;
#endif

/* 12个电机信息数组 */
MotorInfo motorList[MOTOR_TOTAL_NUM];

/* CAN发送函数 - CAN1 */
static void CAN1_MotorSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    (void)busId;
    (void)dataSize;
    extern CAN_HandleTypeDef hcan1;

    // 等待发送邮箱空闲
    while(!((hcan1.Instance->TSR & CAN_TSR_TME0) &&
            (hcan1.Instance->TSR & CAN_TSR_TME1) &&
            (hcan1.Instance->TSR & CAN_TSR_TME2)));

    CAN_Send_StdDataFrame(&hcan1, canId, data);
}

/* CAN发送函数 - CAN2 */
#ifdef CAN2
static void CAN2_MotorSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    (void)busId;
    (void)dataSize;

    // 等待发送邮箱空闲
    while(!((hcan2.Instance->TSR & CAN_TSR_TME0) &&
            (hcan2.Instance->TSR & CAN_TSR_TME1) &&
            (hcan2.Instance->TSR & CAN_TSR_TME2)));

    CAN_Send_StdDataFrame(&hcan2, canId, data);
}
#endif

/* 电机状态通知回调函数 */
static void MotorNotifier(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    (void)busId;
    (void)nodeId;
    (void)cmdId;
    // 用户可在此添加状态变化处理逻辑
}

/**
 * @brief 初始化电机控制模块
 */
void MotorControl_Init(void) {
    // 初始化12个电机信息
    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        // 设置电机ID (1-12)
        motorList[i].id = i + 1;

        // 设置默认名称
        snprintf(motorList[i].name, MOTOR_NAME_MAX_LEN, "Motor_%d", i + 1);

        // 分配总线ID和节点ID
        // CAN1控制1-6号电机 (busId=1, nodeId=0-5)
        // CAN2控制7-12号电机 (busId=2, nodeId=0-5)
        if (i < CAN1_MOTOR_NUM) {
            motorList[i].busId = 1;
            motorList[i].nodeId = i;
        } else {
            motorList[i].busId = 2;
            motorList[i].nodeId = i - CAN1_MOTOR_NUM;
        }

        // 初始化电机访问信息
        motorList[i].accessInfo.busId = motorList[i].busId;
        motorList[i].accessInfo.nodeId = motorList[i].nodeId;
        motorList[i].accessInfo.motorData = &motorList[i].motorData;
        motorList[i].accessInfo.notifier = MotorNotifier;

        // 设置发送函数
        if (motorList[i].busId == 1) {
            motorList[i].accessInfo.sender = CAN1_MotorSend;
        }
#ifdef CAN2
        else {
            motorList[i].accessInfo.sender = CAN2_MotorSend;
        }
#endif

        // 注册电机
        MWRegisterMotor(motorList[i].accessInfo);
    }

    // 启动UART接收
    MotorControl_StartUartReceive();
}

/**
 * @brief 启动UART接收中断
 */
void MotorControl_StartUartReceive(void) {
    HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);
}

/**
 * @brief UART接收回调函数
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // 状态机解析
        switch (parseState) {
            case PARSE_STATE_IDLE:
                if (uartRxByte == CMD_HEADER) {
                    parseState = PARSE_STATE_HEADER;
                    parseIndex = 0;
                    parseBuf[parseIndex++] = uartRxByte;
                }
                break;

            case PARSE_STATE_HEADER:
                if (uartRxByte == CMD_HEADER && parseIndex == 1) {
                    // 双帧头
                    parseBuf[parseIndex++] = uartRxByte;
                } else {
                    parseBuf[parseIndex++] = uartRxByte;
                    parseState = PARSE_STATE_DATA;
                }
                break;

            case PARSE_STATE_DATA:
                parseBuf[parseIndex++] = uartRxByte;
                // 检查是否收到帧尾
                if (uartRxByte == CMD_TAIL && parseIndex >= 4) {
                    // 检查是否是完整的帧尾 (双0x55)
                    if (parseBuf[parseIndex - 2] == CMD_TAIL) {
                        parseState = PARSE_STATE_TAIL;
                    }
                }
                // 防止缓冲区溢出
                if (parseIndex >= sizeof(parseBuf)) {
                    parseState = PARSE_STATE_IDLE;
                }
                break;

            case PARSE_STATE_TAIL:
                // 完成一帧数据接收，处理命令
                MotorControl_ProcessUartData(parseBuf, parseIndex);
                parseState = PARSE_STATE_IDLE;
                break;
        }

        // 继续接收下一个字节
        HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);
    }
}

/**
 * @brief 处理串口接收到的数据
 * @param data 接收到的数据缓冲区
 * @param len 数据长度
 */
void MotorControl_ProcessUartData(uint8_t *data, uint16_t len) {
    if (len < 6) return;  // 最小帧长度: 帧头(2) + 类型(1) + 电机ID(1) + 帧尾(2)

    // 验证帧头
    if (data[0] != CMD_HEADER || data[1] != CMD_HEADER) return;

    // 验证帧尾
    if (data[len - 2] != CMD_TAIL || data[len - 1] != CMD_TAIL) return;

    uint8_t cmdType = data[2];
    uint8_t motorId = data[3];

    // 验证电机ID
    if (motorId < 1 || motorId > MOTOR_TOTAL_NUM) return;

    MotorCtrlCmd cmd;
    cmd.motorId = motorId;

    // 根据命令类型解析数据
    switch (cmdType) {
        case CMD_TYPE_SET_NAME: {
            // 设置电机名称: 帧头(2) + 类型(1) + ID(1) + 名称(n) + 帧尾(2)
            uint8_t nameLen = len - 6;
            if (nameLen > 0 && nameLen < MOTOR_NAME_MAX_LEN) {
                memcpy(motorList[motorId - 1].name, &data[4], nameLen);
                motorList[motorId - 1].name[nameLen] = '\0';
            }
            break;
        }

        case CMD_TYPE_SPEED: {
            // 速度控制: 帧头(2) + 类型(1) + ID(1) + 速度(4) + 帧尾(2)
            cmd.ctrlMode = CTRL_MODE_SPEED;
            memcpy(&cmd.speed, &data[4], sizeof(float));
            MotorControl_SendCmd(&cmd);
            break;
        }

        case CMD_TYPE_TORQUE: {
            // 力矩控制: 帧头(2) + 类型(1) + ID(1) + 力矩(4) + 帧尾(2)
            cmd.ctrlMode = CTRL_MODE_TORQUE;
            memcpy(&cmd.torque, &data[4], sizeof(float));
            MotorControl_SendCmd(&cmd);
            break;
        }

        case CMD_TYPE_POSITION: {
            // 位置控制: 帧头(2) + 类型(1) + ID(1) + 位置(4) + 速度前馈(2) + 力矩前馈(2) + 帧尾(2)
            cmd.ctrlMode = CTRL_MODE_POSITION;
            memcpy(&cmd.position, &data[4], sizeof(float));
            // 可选的速度前馈和力矩前馈
            if (len >= 12) {
                int16_t velFF, torqueFF;
                memcpy(&velFF, &data[8], sizeof(int16_t));
                memcpy(&torqueFF, &data[10], sizeof(int16_t));
                // 这里简化处理，只使用位置值
            }
            MotorControl_SendCmd(&cmd);
            break;
        }

        case CMD_TYPE_MIT: {
            // MIT控制: 帧头(2) + 类型(1) + ID(1) + 位置(4) + 速度(4) + Kp(4) + Kd(4) + 力矩(4) + 帧尾(2)
            cmd.ctrlMode = CTRL_MODE_MIT;
            memcpy(&cmd.position, &data[4], sizeof(float));
            memcpy(&cmd.mitVelFF, &data[8], sizeof(float));
            memcpy(&cmd.mitKp, &data[12], sizeof(float));
            memcpy(&cmd.mitKd, &data[16], sizeof(float));
            memcpy(&cmd.mitTorqueFF, &data[20], sizeof(float));
            MotorControl_SendCmd(&cmd);
            break;
        }

        default:
            break;
    }
}

/**
 * @brief 发送电机控制命令
 * @param cmd 电机控制命令结构体指针
 */
void MotorControl_SendCmd(MotorCtrlCmd *cmd) {
    if (cmd == NULL) return;
    if (cmd->motorId < 1 || cmd->motorId > MOTOR_TOTAL_NUM) return;

    uint8_t motorIndex = cmd->motorId - 1;
    uint8_t busId = motorList[motorIndex].busId;
    uint8_t nodeId = motorList[motorIndex].nodeId;

    switch (cmd->ctrlMode) {
        case CTRL_MODE_SPEED:
            // 速度控制
            MWVelControl(busId, nodeId, cmd->speed, 0.0f);
            break;

        case CTRL_MODE_TORQUE:
            // 力矩控制
            MWTorqueControl(busId, nodeId, cmd->torque);
            break;

        case CTRL_MODE_POSITION:
            // 位置控制
            MWPosControl(busId, nodeId, cmd->position, 0, 0);
            break;

        case CTRL_MODE_MIT: {
            // MIT控制
            MW_MIT_CTRL mit;
            mit.pos = cmd->position;
            mit.vel = cmd->mitVelFF;
            mit.kp = cmd->mitKp;
            mit.kd = cmd->mitKd;
            mit.torque = cmd->mitTorqueFF;
            MWMitControl(busId, nodeId, &mit);
            break;
        }

        default:
            break;
    }
}

/**
 * @brief 获取电机信息
 * @param motorId 电机ID (1-12)
 * @return 电机信息结构体指针
 */
MotorInfo* MotorControl_GetMotorInfo(uint8_t motorId) {
    if (motorId < 1 || motorId > MOTOR_TOTAL_NUM) return NULL;
    return &motorList[motorId - 1];
}

/**
 * @brief 设置电机名称
 * @param motorId 电机ID (1-12)
 * @param name 电机名称
 */
void MotorControl_SetMotorName(uint8_t motorId, const char *name) {
    if (motorId < 1 || motorId > MOTOR_TOTAL_NUM) return;
    if (name == NULL) return;

    strncpy(motorList[motorId - 1].name, name, MOTOR_NAME_MAX_LEN - 1);
    motorList[motorId - 1].name[MOTOR_NAME_MAX_LEN - 1] = '\0';
}

/**
 * @brief CAN接收回调函数 - CAN1
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    extern uint8_t CAN1_buff;

    if (hcan->Instance == CAN1) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, &CAN1_buff);
        // 传入CAN接收的数据和ID，总线ID为1
        MWReceiver(1, canId, &CAN1_buff);
    }
}

#ifdef CAN2
/**
 * @brief CAN接收回调函数 - CAN2
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    extern uint8_t CAN2_buff;

    if (hcan->Instance == CAN2) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, &CAN2_buff);
        // 传入CAN接收的数据和ID，总线ID为2
        MWReceiver(2, canId, &CAN2_buff);
    }
}
#endif

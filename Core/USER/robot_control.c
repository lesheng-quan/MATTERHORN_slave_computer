/**
 * @file    robot_control.c
 * @brief   3-motor MIT control + BMI088 IMU + UART communication implementation
 *
 * @details Runtime flow:
 *          1. PC sends MIT command via UART1
 *          2. UART1 interrupt parses frame → calls MWMitControl via CAN1
 *          3. Motor responds via CAN1 → MWReceiver updates motorDataArr
 *          4. Main loop: read BMI088 → Mahony filter → send UART feedback
 *          5. Watchdog: if no UART command for 50ms → enter damping mode
 */

#include "robot_control.h"
#include "CANDrive.h"
#include "usart.h"
#include <string.h>

/* ======================== External Handles ======================== */
extern CAN_HandleTypeDef hcan1;
extern UART_HandleTypeDef huart1;

/* ======================== Motor SDK Data ======================== */
static MW_MOTOR_DATA motorDataArr[MOTOR_NUM];
static MW_MOTOR_ACCESS_INFO motorAccessArr[MOTOR_NUM];

/* ======================== IMU & Filter ======================== */
static MahonyFilter mahonyFilter;
static BMI088_Data  bmi088Raw;
static uint8_t imuInitialized = 0;

/* ======================== Robot State ======================== */
static RobotState robotState;

/* ======================== Action Scale & Default Pos ======================== */
static const float actionScale[MOTOR_NUM] = {
    HIP_ACTION_SCALE,
    THIGH_ACTION_SCALE,
    SHANK_ACTION_SCALE
};

static const float dofPosDefault[MOTOR_NUM] = {
    HIP_DEFAULT_POS,
    THIGH_DEFAULT_POS,
    SHANK_DEFAULT_POS
};

/* ======================== Watchdog ======================== */
static uint32_t lastCmdTick = 0;
static uint8_t  motorsEnabled = 0;

/* ======================== CAN Send Function ======================== */
static void CAN1_MotorSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize)
{
    (void)busId;
    (void)dataSize;
    /* Wait for TX mailbox to be free */
    while (!((hcan1.Instance->TSR & CAN_TSR_TME0) &&
             (hcan1.Instance->TSR & CAN_TSR_TME1) &&
             (hcan1.Instance->TSR & CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan1, canId, data);
}

/* ======================== Motor Notify Callback ======================== */
static void MotorNotifyCallback(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId)
{
    (void)busId;
    (void)nodeId;
    (void)cmdId;
    /* User can extend this for state change notifications */
}

/* ======================== CRC16-CCITT ======================== */
static uint16_t CRC16_Calc(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ======================== UART TX ======================== */
#define UART_TX_BUF_SIZE    256
static uint8_t uartTxBuf[UART_TX_BUF_SIZE];

static void UartSendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t payloadLen)
{
    if (payloadLen + 9 > UART_TX_BUF_SIZE) return;  /* Safety check */

    uint16_t idx = 0;

    /* Frame header */
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;

    /* LEN = TYPE(1) + SEQ(1) + PAYLOAD(N) + CRC16(2) */
    uint8_t len = 1 + 1 + payloadLen + 2;
    uartTxBuf[idx++] = len;

    /* TYPE */
    uartTxBuf[idx++] = type;

    /* SEQ */
    uartTxBuf[idx++] = seq;

    /* PAYLOAD */
    memcpy(&uartTxBuf[idx], payload, payloadLen);
    idx += payloadLen;

    /* CRC16 over LEN, TYPE, SEQ, PAYLOAD */
    uint16_t crc = CRC16_Calc(&uartTxBuf[2], 1 + 1 + 1 + payloadLen);  /* from LEN to end of payload */
    uartTxBuf[idx++] = (uint8_t)(crc & 0xFF);
    uartTxBuf[idx++] = (uint8_t)((crc >> 8) & 0xFF);

    /* Frame tail */
    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;

    HAL_UART_Transmit(&huart1, uartTxBuf, idx, 50);
}

/* ======================== UART RX Parsing ======================== */
#define UART_RX_BUF_SIZE    256

typedef enum {
    PARSE_IDLE = 0,
    PARSE_HEADER_2,
    PARSE_LEN,
    PARSE_TYPE,
    PARSE_SEQ,
    PARSE_PAYLOAD,
    PARSE_CRC_L,
    PARSE_CRC_H,
    PARSE_TAIL_1,
    PARSE_TAIL_2
} UartParseState;

static UartParseState parseState = PARSE_IDLE;
static uint8_t  parseBuf[UART_RX_BUF_SIZE];
static uint16_t parseIdx = 0;
static uint8_t  uartRxByte;
static uint8_t  parseLen = 0;
static uint8_t  parseType = 0;
static uint8_t  parseSeq = 0;
static uint16_t parsePayloadLen = 0;
static uint16_t parseCrc = 0;

static void ProcessUartFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t payloadLen);

void RobotControl_UartRxHandler(uint8_t byte)
{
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
            parseState = PARSE_LEN;
        } else {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_LEN:
        parseLen = byte;
        parseBuf[parseIdx++] = byte;
        parseState = PARSE_TYPE;
        break;

    case PARSE_TYPE:
        parseType = byte;
        parseBuf[parseIdx++] = byte;
        parseState = PARSE_SEQ;
        break;

    case PARSE_SEQ:
        parseSeq = byte;
        parseBuf[parseIdx++] = byte;
        /* payloadLen = LEN - TYPE(1) - SEQ(1) - CRC16(2) */
        if (parseLen >= 4) {
            parsePayloadLen = parseLen - 4;
            parseIdx = 0;  /* Reset for payload only */
            parseState = PARSE_PAYLOAD;
        } else {
            parseState = PARSE_IDLE;  /* Invalid length */
        }
        break;

    case PARSE_PAYLOAD:
        if (parseIdx < UART_RX_BUF_SIZE) {
            parseBuf[parseIdx++] = byte;
        }
        if (parseIdx >= parsePayloadLen) {
            parseState = PARSE_CRC_L;
        }
        break;

    case PARSE_CRC_L:
        parseCrc = byte;
        parseState = PARSE_CRC_H;
        break;

    case PARSE_CRC_H:
        parseCrc |= ((uint16_t)byte << 8);
        parseState = PARSE_TAIL_1;
        break;

    case PARSE_TAIL_1:
        if (byte == UART_FRAME_TAIL_0) {
            parseState = PARSE_TAIL_2;
        } else {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_TAIL_2:
        if (byte == UART_FRAME_TAIL_1) {
            /* Verify CRC16 */
            /* CRC is calculated over: LEN + TYPE + SEQ + PAYLOAD */
            /* Reconstruct the full frame bytes for CRC check */
            uint8_t crcBuf[256];
            uint16_t crcIdx = 0;
            /* LEN byte is at parseBuf[2] (header0, header1, len) */
            /* We need: LEN, TYPE, SEQ, PAYLOAD */
            crcBuf[crcIdx++] = parseLen;    /* LEN */
            crcBuf[crcIdx++] = parseType;   /* TYPE */
            crcBuf[crcIdx++] = parseSeq;    /* SEQ */
            memcpy(&crcBuf[crcIdx], parseBuf, parsePayloadLen);  /* PAYLOAD */
            crcIdx += parsePayloadLen;

            uint16_t calcCrc = CRC16_Calc(crcBuf, crcIdx);
            if (calcCrc == parseCrc) {
                /* CRC OK, process frame */
                ProcessUartFrame(parseType, parseSeq, parseBuf, parsePayloadLen);
            }
        }
        parseState = PARSE_IDLE;
        break;

    default:
        parseState = PARSE_IDLE;
        break;
    }
}

/* ======================== Process UART Command Frame ======================== */
static void ProcessUartFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t payloadLen)
{
    (void)seq;

    /* Update watchdog timestamp */
    lastCmdTick = HAL_GetTick();

    switch (type) {
    case UART_CMD_MIT_CONTROL: {
        /* Payload: 3 motors × (pos:4 + vel:4 + kp:4 + kd:4 + torque:4) = 60 bytes */
        if (payloadLen < 60) break;

        MW_MIT_CTRL mit[MOTOR_NUM];
        uint16_t offset = 0;
        for (int i = 0; i < MOTOR_NUM; i++) {
            memcpy(&mit[i].pos,    &payload[offset], 4); offset += 4;
            memcpy(&mit[i].vel,    &payload[offset], 4); offset += 4;
            memcpy(&mit[i].kp,     &payload[offset], 4); offset += 4;
            memcpy(&mit[i].kd,     &payload[offset], 4); offset += 4;
            memcpy(&mit[i].torque, &payload[offset], 4); offset += 4;
        }
        RobotControl_SendMIT(mit);
        break;
    }

    case UART_CMD_ENABLE:
        RobotControl_EnableMotors();
        break;

    case UART_CMD_DISABLE:
        RobotControl_DisableMotors();
        break;

    case UART_CMD_CLEAR_ERROR:
        RobotControl_ClearMotorErrors();
        break;

    case UART_CMD_SET_MODE: {
        /* Payload: ctrlMode(1) + inputMode(1) = 2 bytes */
        if (payloadLen < 2) break;
        MW_CONTROL_MODE ctrlMode  = (MW_CONTROL_MODE)payload[0];
        MW_INPUT_MODE   inputMode = (MW_INPUT_MODE)payload[1];
        for (int i = 0; i < MOTOR_NUM; i++) {
            MWSetControllerMode(MOTOR_BUS_ID, i, ctrlMode, inputMode);
        }
        break;
    }

    default:
        break;
    }
}

/* ======================== Update Feedback from SDK ======================== */
static void UpdateFeedbackFromSDK(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        /* MIT feedback (pos, vel, torque from motor response) */
        robotState.motor[i].pos    = (float)motorDataArr[i].motorMIT.pos;
        robotState.motor[i].vel    = (float)motorDataArr[i].motorMIT.vel;
        robotState.motor[i].torque = (float)motorDataArr[i].motorMIT.torque;

        /* Heartbeat feedback */
        robotState.heartbeat[i].axisError = motorDataArr[i].heartBeat.ErrorStatus.axisError;
        robotState.heartbeat[i].state     = motorDataArr[i].heartBeat.currentState;
        robotState.heartbeat[i].flags     = (motorDataArr[i].heartBeat.ErrorStatus.motorErrorFlag) |
                                            (motorDataArr[i].heartBeat.ErrorStatus.encoderErrorFlag << 1) |
                                            (motorDataArr[i].heartBeat.ErrorStatus.controllerErrorFlag << 2) |
                                            (motorDataArr[i].heartBeat.ErrorStatus.ErrorFlag << 3);
    }
}

/* ======================== UART Feedback Sequence ======================== */
static uint8_t fbSeq = 0;

/* ======================== Send State Feedback (0x81) ======================== */
static void SendStateFeedback(void)
{
    uint8_t payload[128];
    uint16_t idx = 0;

    /* tick (4 bytes) */
    memcpy(&payload[idx], &robotState.tick, 4); idx += 4;

    /* 3 motors MIT feedback: pos(4) + vel(4) + torque(4) = 12 bytes each */
    for (int i = 0; i < MOTOR_NUM; i++) {
        memcpy(&payload[idx], &robotState.motor[i].pos, 4);    idx += 4;
        memcpy(&payload[idx], &robotState.motor[i].vel, 4);    idx += 4;
        memcpy(&payload[idx], &robotState.motor[i].torque, 4); idx += 4;
    }

    /* IMU: rpy[3] (12 bytes) + gyro[3] (12 bytes) + acc[3] (12 bytes) */
    memcpy(&payload[idx], &robotState.imu.rpy[0], 12);  idx += 12;
    memcpy(&payload[idx], &robotState.imu.gyro[0], 12); idx += 12;
    memcpy(&payload[idx], &robotState.imu.acc[0], 12);  idx += 12;

    UartSendFrame(UART_FB_STATE, fbSeq++, payload, idx);
}

/* ======================== Send Heartbeat Feedback (0x82) ======================== */
static void SendHeartbeatFeedback(void)
{
    uint8_t payload[32];
    uint16_t idx = 0;

    /* 3 motors heartbeat: error(4) + state(1) + flags(1) = 6 bytes each */
    for (int i = 0; i < MOTOR_NUM; i++) {
        memcpy(&payload[idx], &robotState.heartbeat[i].axisError, 4); idx += 4;
        payload[idx++] = robotState.heartbeat[i].state;
        payload[idx++] = robotState.heartbeat[i].flags;
    }

    /* System status byte */
    payload[idx++] = robotState.status;

    UartSendFrame(UART_FB_HEARTBEAT, fbSeq++, payload, idx);
}

/* ======================== Watchdog Check ======================== */
static void WatchdogCheck(void)
{
    if (motorsEnabled && (HAL_GetTick() - lastCmdTick > WATCHDOG_TIMEOUT_MS)) {
        /* No command received for too long → enter damping mode */
        MW_MIT_CTRL safeMit = {
            .pos    = 0.0f,
            .vel    = 0.0f,
            .kp     = 0.0f,
            .kd     = 2.0f,   /* Damping only */
            .torque = 0.0f
        };
        for (int i = 0; i < MOTOR_NUM; i++) {
            MWMitControl(MOTOR_BUS_ID, i, &safeMit);
        }
        robotState.status |= STATUS_WATCHDOG;
    } else {
        robotState.status &= ~STATUS_WATCHDOG;
    }
}

/* ======================== Public API Implementation ======================== */

void RobotControl_Init(void)
{
    /* Step 1: Initialize CAN filter (already done in can.c, but ensure) */
    CanFilter_Init(&hcan1);

    /* Step 2: Register 3 motors with MW SDK */
    for (int i = 0; i < MOTOR_NUM; i++) {
        motorAccessArr[i].busId     = MOTOR_BUS_ID;
        motorAccessArr[i].nodeId    = i;  /* nodeId 0, 1, 2 */
        motorAccessArr[i].motorData = &motorDataArr[i];
        motorAccessArr[i].sender    = CAN1_MotorSend;
        motorAccessArr[i].notifier  = MotorNotifyCallback;
        MWRegisterMotor(motorAccessArr[i]);
    }

    /* Step 3: Start CAN1 */
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* Step 4: Configure motors for MIT mode */
    for (int i = 0; i < MOTOR_NUM; i++) {
        /* Set torque control + MIT input mode */
        MWSetControllerMode(MOTOR_BUS_ID, i, MW_TORQUE_CONTROL, MW_MIT_INPUT);
        HAL_Delay(2);

        /* Set velocity and current limits */
        MWSetLimits(MOTOR_BUS_ID, i, 30.0f, 20.0f);
        HAL_Delay(2);
    }

    /* Step 5: Initialize BMI088 IMU */
    BMI088_Status imuStatus = BMI088_Init();
    if (imuStatus == BMI088_OK) {
        imuInitialized = 1;
    } else {
        imuInitialized = 0;
    }

    /* Step 6: Initialize Mahony filter */
    MahonyFilter_Init(&mahonyFilter);

    /* Step 7: Start UART1 receive */
    HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);

    /* Step 8: Clear state */
    memset(&robotState, 0, sizeof(robotState));
    lastCmdTick = HAL_GetTick();

    /* Set initial status flags */
    if (imuInitialized) {
        robotState.status |= STATUS_IMU_OK;
    }
    robotState.status |= STATUS_CAN_OK;
}

void RobotControl_Update(void)
{
    /* Update tick */
    robotState.tick = HAL_GetTick();

    /* Step 1: Read IMU data */
    if (imuInitialized) {
        BMI088_ReadAll(&bmi088Raw);

        /* Update Mahony filter (dt = 2ms = 0.002s for 500Hz) */
        MahonyFilter_Update(&mahonyFilter,
                            bmi088Raw.gyro[0], bmi088Raw.gyro[1], bmi088Raw.gyro[2],
                            bmi088Raw.accel[0], bmi088Raw.accel[1], bmi088Raw.accel[2],
                            0.002f);

        /* Get Euler angles */
        MahonyFilter_GetRPY(&mahonyFilter,
                            &robotState.imu.rpy[0],
                            &robotState.imu.rpy[1],
                            &robotState.imu.rpy[2]);

        /* Copy raw gyro and accel */
        memcpy(robotState.imu.gyro, bmi088Raw.gyro, sizeof(bmi088Raw.gyro));
        memcpy(robotState.imu.acc,  bmi088Raw.accel, sizeof(bmi088Raw.accel));
    }

    /* Step 2: Update motor feedback from SDK */
    UpdateFeedbackFromSDK();

    /* Step 3: Send UART feedback to PC */
    SendStateFeedback();
    SendHeartbeatFeedback();

    /* Step 4: Watchdog check */
    WatchdogCheck();
}

void RobotControl_SendMIT(MW_MIT_CTRL mit[MOTOR_NUM])
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        MWMitControl(MOTOR_BUS_ID, i, &mit[i]);
    }
}

void RobotControl_EnableMotors(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        /* First set MIT mode, then enter closed loop */
        MWSetControllerMode(MOTOR_BUS_ID, i, MW_TORQUE_CONTROL, MW_MIT_INPUT);
        HAL_Delay(2);
        MWSetAxisState(MOTOR_BUS_ID, i, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        HAL_Delay(2);
    }
    motorsEnabled = 1;
    robotState.status |= STATUS_MOTORS_ENABLED;
    lastCmdTick = HAL_GetTick();
}

void RobotControl_DisableMotors(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        MWSetAxisState(MOTOR_BUS_ID, i, MW_AXIS_STATE_IDLE);
        HAL_Delay(2);
    }
    motorsEnabled = 0;
    robotState.status &= ~STATUS_MOTORS_ENABLED;
}

void RobotControl_ClearMotorErrors(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        MWClearErrors(MOTOR_BUS_ID, i);
        HAL_Delay(2);
    }
}

const RobotState* RobotControl_GetState(void)
{
    return &robotState;
}

void RobotControl_ActionToGoalPos(const float action[3], float goal_pos[3])
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        goal_pos[i] = action[i] * actionScale[i] + dofPosDefault[i];
    }
}

/* ======================== CAN RX Callback ======================== */
void RobotControl_CAN1RxCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t buf[8];
    if (hcan->Instance == CAN1) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, buf);
        MWReceiver(MOTOR_BUS_ID, canId, buf);
    }
}

/* ======================== HAL Callback Overrides ======================== */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    RobotControl_CAN1RxCallback(hcan);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        RobotControl_UartRxHandler(uartRxByte);
        HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);
    }
}

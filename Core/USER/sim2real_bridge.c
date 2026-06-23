/**
 * @file    sim2real_bridge.c
 * @brief   12-motor MIT control + BMI088 IMU + Lite3-compatible UART protocol
 *
 * @details Runtime flow:
 *          1. Jetson sends MIT command per leg via UART1
 *          2. UART1 interrupt parses frame → dispatches to CAN per-leg
 *          3. Motor responds via CAN → MWReceiver updates motorDataArr
 *          4. Main loop: read BMI088 → Mahony filter → send UART feedback
 *          5. Watchdog: if no UART command for 50ms → enter damping mode
 *
 *          Protocol: 0xAA 0xAA | TYPE | [legId] | PAYLOAD | 0x55 0x55
 *          CMD  MIT (0x03): 66 bytes/leg, 3×(pos+vel+kp+kd+torque) float32
 *          FB   Encoder (0x81): 12×(pos+vel) float32
 *          FB   Heartbeat(0x82): 12×(axisError+state+flags+life)
 *          FB   MIT (0x83): 12×(pos+vel+torque) float32 — used by Lite3 for joint state
 *          FB   IMU (0x84): rpy[3]+gyro[3]+acc[3] float32 — deg, deg/s, m/s^2
 */

#include "sim2real_bridge.h"
#include "usart.h"
#include <string.h>

/* ======================== External Handles ======================== */
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart2;

/* ======================== Motor Mapping Table ======================== */
/*
 * Motor 0-2:   FL (CAN1 nodeId 0-2) — Hip, Thigh, Shank
 * Motor 3-5:   FR (CAN1 nodeId 3-5) — Hip, Thigh, Shank
 * Motor 6-8:   RL (CAN2 nodeId 0-2) — Hip, Thigh, Shank
 * Motor 9-11:  RR (CAN2 nodeId 3-5) — Hip, Thigh, Shank
 */
static const MotorMapEntry motorMap[MOTOR_TOTAL_NUM] = {
    /* motorId, busId, nodeId, leg,    joint          */
    {  0,  1,  0,  LEG_FL,  LEG_JOINT_HIP   },
    {  1,  1,  1,  LEG_FL,  LEG_JOINT_THIGH },
    {  2,  1,  2,  LEG_FL,  LEG_JOINT_SHANK },
    {  3,  1,  3,  LEG_FR,  LEG_JOINT_HIP   },
    {  4,  1,  4,  LEG_FR,  LEG_JOINT_THIGH },
    {  5,  1,  5,  LEG_FR,  LEG_JOINT_SHANK },
    {  6,  2,  0,  LEG_RL,  LEG_JOINT_HIP   },
    {  7,  2,  1,  LEG_RL,  LEG_JOINT_THIGH },
    {  8,  2,  2,  LEG_RL,  LEG_JOINT_SHANK },
    {  9,  2,  3,  LEG_RR,  LEG_JOINT_HIP   },
    { 10,  2,  4,  LEG_RR,  LEG_JOINT_THIGH },
    { 11,  2,  5,  LEG_RR,  LEG_JOINT_SHANK },
};

/* Leg start indices in motor array (0-based) */
static const uint8_t legMotorStart[LEG_NUM] = {0, 3, 6, 9};

/* ======================== Motor SDK Data ======================== */
static MW_MOTOR_DATA motorDataArr[MOTOR_TOTAL_NUM];
static MW_MOTOR_ACCESS_INFO motorAccessArr[MOTOR_TOTAL_NUM];

/* ======================== IMU & Filter ======================== */
static MahonyFilter mahonyFilter;
static BMI088_Data  bmi088Raw;
static uint8_t imuInitialized = 0;

/* ======================== Feedback Data ======================== */
static MotorMITFeedback   mitFeedback[MOTOR_TOTAL_NUM];
static MotorHeartbeat     heartbeatFeedback[MOTOR_TOTAL_NUM];
static ImuFeedback        imuFeedback;

/* ======================== Watchdog ======================== */
static uint32_t lastCmdTick = 0;
static uint8_t  motorsEnabled = 0;

/* ======================== CAN Send Functions ======================== */
static void CAN1_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize)
{
    (void)busId;
    (void)dataSize;
    /* Wait for all 3 TX mailboxes to be free */
    while (!((hcan1.Instance->TSR & CAN_TSR_TME0) &&
             (hcan1.Instance->TSR & CAN_TSR_TME1) &&
             (hcan1.Instance->TSR & CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan1, canId, data);
}

static void CAN2_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize)
{
    (void)busId;
    (void)dataSize;
    while (!((hcan2.Instance->TSR & CAN_TSR_TME0) &&
             (hcan2.Instance->TSR & CAN_TSR_TME1) &&
             (hcan2.Instance->TSR & CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan2, canId, data);
}

/* Motor notify callback (empty — can be extended for state change hooks) */
static void MotorNotifyCallback(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId)
{
    (void)busId;
    (void)nodeId;
    (void)cmdId;
}

/* ======================== UART RX Parsing ======================== */
#define UART_RX_BUF_SIZE    128

typedef enum {
    PARSE_IDLE = 0,
    PARSE_HEADER_2,
    PARSE_DATA,
    PARSE_TAIL_1,
    PARSE_TAIL_2
} UartParseState;

static UartParseState parseState = PARSE_IDLE;
static uint8_t  parseBuf[UART_RX_BUF_SIZE];
static uint16_t parseIdx = 0;
static uint8_t  uartRxByte;

/* ======================== UART TX Buffer ======================== */
#define UART_TX_BUF_SIZE    200
static uint8_t uartTxBuf[UART_TX_BUF_SIZE];

/* ======================== Internal Function Declarations ======================== */
static void ProcessUartFrame(const uint8_t *frame, uint16_t len);
static void SendMITToMotor(uint8_t motorIndex, float pos, float vel, float kp, float kd, float torque);
static void UpdateFeedbackFromSDK(void);
static void UartSendBuf(const uint8_t *data, uint16_t len);
static void SendEncoderFeedback(void);
static void SendHeartbeatFeedback(void);
static void SendMITFeedback(void);
static void SendIMUFeedback(void);
static void WatchdogCheck(void);

/* ======================== Init ======================== */
void Sim2RealBridge_Init(void)
{
    /* Step 1: Initialize CAN filters */
    CanFilter_Init(&hcan1);
    CanFilter_Init(&hcan2);

    /* Step 2: Register 12 motors with MW SDK */
    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        motorAccessArr[i].busId     = motorMap[i].busId;
        motorAccessArr[i].nodeId    = motorMap[i].nodeId;
        motorAccessArr[i].motorData = &motorDataArr[i];
        motorAccessArr[i].notifier  = MotorNotifyCallback;

        if (motorMap[i].busId == 1) {
            motorAccessArr[i].sender = CAN1_Send;
        } else {
            motorAccessArr[i].sender = CAN2_Send;
        }

        MWRegisterMotor(motorAccessArr[i]);
    }

    /* Step 3: Start CAN reception interrupts */
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

    /* Step 4: Initialize BMI088 IMU */
    BMI088_Status imuStatus = BMI088_Init();
    if (imuStatus == BMI088_OK) {
        imuInitialized = 1;
    } else {
        imuInitialized = 0;
    }

    /* Step 5: Initialize Mahony filter */
    MahonyFilter_Init(&mahonyFilter);

    /* Step 6: Start UART2 receive interrupt */
    HAL_UART_Receive_IT(&huart2, &uartRxByte, 1);

    /* Step 7: Clear feedback data */
    memset(mitFeedback,       0, sizeof(mitFeedback));
    memset(heartbeatFeedback, 0, sizeof(heartbeatFeedback));
    memset(&imuFeedback,      0, sizeof(imuFeedback));

    lastCmdTick = HAL_GetTick();
}

/* ======================== Main Loop Update ======================== */
void Sim2RealBridge_Update(void)
{
    /* Step 1: Read IMU data */
    if (imuInitialized) {
        BMI088_ReadAll(&bmi088Raw);

        /* Update Mahony filter (dt = 2ms = 0.002s for 500Hz) */
        MahonyFilter_Update(&mahonyFilter,
                            bmi088Raw.gyro[0], bmi088Raw.gyro[1], bmi088Raw.gyro[2],
                            bmi088Raw.accel[0], bmi088Raw.accel[1], bmi088Raw.accel[2],
                            0.002f);

        /* Get Euler angles in degrees (matches Lite3 expectation) */
        MahonyFilter_GetRPY(&mahonyFilter,
                            &imuFeedback.rpy[0],
                            &imuFeedback.rpy[1],
                            &imuFeedback.rpy[2]);

        /* Copy raw gyro (deg/s) and accel (m/s^2) — already in correct units */
        memcpy(imuFeedback.gyro, bmi088Raw.gyro, sizeof(bmi088Raw.gyro));
        memcpy(imuFeedback.acc,  bmi088Raw.accel, sizeof(bmi088Raw.accel));
    }

    /* Step 2: Update motor feedback from SDK */
    UpdateFeedbackFromSDK();

    /* Step 3: Send UART feedback to Jetson */
    SendMITFeedback();        /* 0x83 — joint state (required by Lite3) */
    SendIMUFeedback();        /* 0x84 — IMU data (required by Lite3 IMU_SOURCE=1) */
    SendEncoderFeedback();    /* 0x81 — encoder (diagnostic) */
    SendHeartbeatFeedback();  /* 0x82 — heartbeat (diagnostic) */

    /* Step 4: Watchdog check */
    WatchdogCheck();
}

/* ======================== UART RX Byte Handler ======================== */
void Sim2RealBridge_UartRxHandler(uint8_t byte)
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
            parseState = PARSE_DATA;
        } else {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_DATA:
        if (parseIdx < UART_RX_BUF_SIZE) {
            parseBuf[parseIdx++] = byte;
        }
        /* Check for tail first byte: must have enough data (>5 bytes minimum) */
        if (byte == UART_FRAME_TAIL_0 && parseIdx >= 6) {
            parseState = PARSE_TAIL_1;
        }
        /* Overflow protection */
        if (parseIdx >= UART_RX_BUF_SIZE) {
            parseState = PARSE_IDLE;
        }
        break;

    case PARSE_TAIL_1:
        if (byte == UART_FRAME_TAIL_1) {
            parseBuf[parseIdx++] = byte;
            /* Complete frame received — process it */
            ProcessUartFrame(parseBuf, parseIdx);
        }
        parseState = PARSE_IDLE;
        break;

    default:
        parseState = PARSE_IDLE;
        break;
    }
}

/* ======================== UART Frame Processing ======================== */
static void ProcessUartFrame(const uint8_t *frame, uint16_t len)
{
    /* Minimum frame: header(2) + type(1) + tail(2) = 5 bytes */
    /* With legId: header(2) + type(1) + legId(1) + tail(2) = 6 bytes */
    if (len < 5) return;
    if (frame[0] != UART_FRAME_HEADER_0 || frame[1] != UART_FRAME_HEADER_1) return;
    if (frame[len - 2] != UART_FRAME_TAIL_0 || frame[len - 1] != UART_FRAME_TAIL_1) return;

    uint8_t cmdType = frame[2];

    /* Update watchdog timestamp on any valid command */
    lastCmdTick = HAL_GetTick();

    switch (cmdType) {
    case UART_CMD_MIT: {
        /*
         * MIT command (0x03):
         *   header(2) + type(1) + legId(1) + 3×(pos4+vel4+kp4+kd4+torque4) + tail(2) = 66 bytes
         *   Payload starts at offset 3 (after type)
         */
        if (len < MIT_CMD_FRAME_SIZE) break;

        uint8_t legId = frame[3];
        if (legId >= LEG_NUM) break;

        uint8_t startIdx = legMotorStart[legId];
        uint16_t offset = 4;  /* Skip header(2) + type(1) + legId(1) */

        for (int j = 0; j < LEG_MOTOR_NUM; j++) {
            float pos, vel, kp, kd, torque;
            memcpy(&pos,    &frame[offset],      4); offset += 4;
            memcpy(&vel,    &frame[offset],      4); offset += 4;
            memcpy(&kp,     &frame[offset],      4); offset += 4;
            memcpy(&kd,     &frame[offset],      4); offset += 4;
            memcpy(&torque, &frame[offset],      4); offset += 4;

            uint8_t idx = startIdx + j;
            SendMITToMotor(idx, pos, vel, kp, kd, torque);
        }
        break;
    }

    case UART_CMD_ENABLE: {
        /* Enable command: header(2)+type(1)+legId(1)+tail(2) = 6 bytes */
        uint8_t legId = frame[3];
        if (legId >= LEG_NUM) break;

        uint8_t startIdx = legMotorStart[legId];
        for (int j = 0; j < LEG_MOTOR_NUM; j++) {
            uint8_t idx = startIdx + j;
            /* Set MIT mode and enter closed loop */
            MWSetControllerMode(motorMap[idx].busId, motorMap[idx].nodeId,
                                MW_TORQUE_CONTROL, MW_MIT_INPUT);
            HAL_Delay(1);
            MWSetAxisState(motorMap[idx].busId, motorMap[idx].nodeId,
                           MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            HAL_Delay(1);
        }
        motorsEnabled = 1;
        break;
    }

    case UART_CMD_DISABLE: {
        /* Disable command */
        uint8_t legId = frame[3];
        if (legId >= LEG_NUM) break;

        uint8_t startIdx = legMotorStart[legId];
        for (int j = 0; j < LEG_MOTOR_NUM; j++) {
            uint8_t idx = startIdx + j;
            MWSetAxisState(motorMap[idx].busId, motorMap[idx].nodeId,
                           MW_AXIS_STATE_IDLE);
            HAL_Delay(1);
        }
        break;
    }

    case UART_CMD_CLEAR_ERROR: {
        /* Clear error command */
        uint8_t legId = frame[3];
        if (legId >= LEG_NUM) break;

        uint8_t startIdx = legMotorStart[legId];
        for (int j = 0; j < LEG_MOTOR_NUM; j++) {
            uint8_t idx = startIdx + j;
            MWClearErrors(motorMap[idx].busId, motorMap[idx].nodeId);
            HAL_Delay(1);
        }
        break;
    }

    default:
        break;
    }
}

/* ======================== Send MIT Command to Single Motor ======================== */
static void SendMITToMotor(uint8_t motorIndex, float pos, float vel, float kp, float kd, float torque)
{
    if (motorIndex >= MOTOR_TOTAL_NUM) return;

    MW_MIT_CTRL mwMit;
    mwMit.pos    = pos;
    mwMit.vel    = vel;
    mwMit.kp     = kp;
    mwMit.kd     = kd;
    mwMit.torque = torque;

    uint8_t busId  = motorMap[motorIndex].busId;
    uint8_t nodeId = motorMap[motorIndex].nodeId;
    MWMitControl(busId, nodeId, &mwMit);
}

/* ======================== Update Feedback from SDK ======================== */
static void UpdateFeedbackFromSDK(void)
{
    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        /* MIT feedback (pos, vel, torque) — used by Lite3 0x83 parser */
        mitFeedback[i].pos    = (float)motorDataArr[i].motorMIT.pos;
        mitFeedback[i].vel    = (float)motorDataArr[i].motorMIT.vel;
        mitFeedback[i].torque = (float)motorDataArr[i].motorMIT.torque;

        /* Heartbeat feedback */
        heartbeatFeedback[i].axisError = motorDataArr[i].heartBeat.ErrorStatus.axisError;
        heartbeatFeedback[i].state     = motorDataArr[i].heartBeat.currentState;
        heartbeatFeedback[i].flags     = (motorDataArr[i].heartBeat.ErrorStatus.motorErrorFlag) |
                                         (motorDataArr[i].heartBeat.ErrorStatus.encoderErrorFlag << 1) |
                                         (motorDataArr[i].heartBeat.ErrorStatus.controllerErrorFlag << 2) |
                                         (motorDataArr[i].heartBeat.ErrorStatus.ErrorFlag << 3);
        heartbeatFeedback[i].life      = motorDataArr[i].heartBeat.life;
    }
}

/* ======================== UART TX Helper ======================== */
static void UartSendBuf(const uint8_t *data, uint16_t len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)data, len, 100);
}

/* ======================== Send Encoder Feedback (0x81) ======================== */
/*
 * Frame: AA AA | 81 | 12×(pos4+vel4) | 55 55 = 101 bytes
 * Note: Lite3 ignores 0x81 frames, uses 0x83 MIT instead for joint state.
 *       Sent here for diagnostics / cross-validation.
 */
static void SendEncoderFeedback(void)
{
    uint16_t idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FB_ENCODER;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        float posEst = motorDataArr[i].encoderEstimates.encoderPosEstimate;
        float velEst = motorDataArr[i].encoderEstimates.encoderVelEstimate;
        memcpy(&uartTxBuf[idx], &posEst, 4); idx += 4;
        memcpy(&uartTxBuf[idx], &velEst, 4); idx += 4;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendBuf(uartTxBuf, idx);
}

/* ======================== Send Heartbeat Feedback (0x82) ======================== */
/*
 * Frame: AA AA | 82 | 12×(axisError4+state1+flags1+life1) | 55 55 = 89 bytes
 * Note: Lite3 uses this in ProcessHeartbeatFeedback for motor health monitoring.
 */
static void SendHeartbeatFeedback(void)
{
    uint16_t idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FB_HEARTBEAT;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        memcpy(&uartTxBuf[idx], &heartbeatFeedback[i].axisError, 4); idx += 4;
        uartTxBuf[idx++] = heartbeatFeedback[i].state;
        uartTxBuf[idx++] = heartbeatFeedback[i].flags;
        uartTxBuf[idx++] = heartbeatFeedback[i].life;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendBuf(uartTxBuf, idx);
}

/* ======================== Send MIT Feedback (0x83) ======================== */
/*
 * Frame: AA AA | 83 | 12×(pos4+vel4+torque4) | 55 55 = 149 bytes
 * Units: radians, radians/s, Nm (matches MW motor MIT mode)
 * This is the PRIMARY feedback used by Lite3's SerialRobotInterface
 * to update joint_pos_, joint_vel_, joint_tau_ and advance tick_.
 */
static void SendMITFeedback(void)
{
    uint16_t idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FB_MIT;

    for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
        memcpy(&uartTxBuf[idx], &mitFeedback[i].pos,    4); idx += 4;
        memcpy(&uartTxBuf[idx], &mitFeedback[i].vel,    4); idx += 4;
        memcpy(&uartTxBuf[idx], &mitFeedback[i].torque, 4); idx += 4;
    }

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendBuf(uartTxBuf, idx);
}

/* ======================== Send IMU Feedback (0x84) ======================== */
/*
 * Frame: AA AA | 84 | rpy[3]+gyro[3]+acc[3] | 55 55 = 41 bytes
 * Units: rpy = degrees, gyro = deg/s, acc = m/s^2
 *
 * Lite3's ProcessImuFeedback (IMU_SOURCE=1):
 *   - Reads 9 floats from payload
 *   - Calls Stm32ImuSource::InjectFromStm32(rpy_deg, gyro_dps, acc_mps2)
 *   - Stm32ImuSource converts deg→rad, deg/s→rad/s, acc stays as m/s^2
 */
static void SendIMUFeedback(void)
{
    uint16_t idx = 0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_0;
    uartTxBuf[idx++] = UART_FRAME_HEADER_1;
    uartTxBuf[idx++] = UART_FB_IMU;

    /* rpy[3] — degrees */
    memcpy(&uartTxBuf[idx], imuFeedback.rpy, 12);  idx += 12;
    /* gyro[3] — deg/s */
    memcpy(&uartTxBuf[idx], imuFeedback.gyro, 12); idx += 12;
    /* acc[3] — m/s^2 */
    memcpy(&uartTxBuf[idx], imuFeedback.acc, 12);  idx += 12;

    uartTxBuf[idx++] = UART_FRAME_TAIL_0;
    uartTxBuf[idx++] = UART_FRAME_TAIL_1;
    UartSendBuf(uartTxBuf, idx);
}

/* ======================== Watchdog Check ======================== */
static void WatchdogCheck(void)
{
    if (motorsEnabled && (HAL_GetTick() - lastCmdTick > WATCHDOG_TIMEOUT_MS)) {
        /* No command received for too long → enter damping mode on all motors */
        MW_MIT_CTRL safeMit = {
            .pos    = 0.0f,
            .vel    = 0.0f,
            .kp     = 0.0f,
            .kd     = 2.0f,   /* Damping only */
            .torque = 0.0f
        };
        for (int i = 0; i < MOTOR_TOTAL_NUM; i++) {
            MWMitControl(motorMap[i].busId, motorMap[i].nodeId, &safeMit);
        }
    }
}

/* ======================== Query Interface ======================== */
const MotorMapEntry* Sim2RealBridge_GetMotorMap(uint8_t motorId)
{
    if (motorId >= MOTOR_TOTAL_NUM) return NULL;
    return &motorMap[motorId];
}

/* ======================== CAN RX Callbacks ======================== */
void Sim2RealBridge_CAN1RxCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t buf[8];
    if (hcan->Instance == CAN1) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, buf);
        MWReceiver(1, canId, buf);
    }
}

void Sim2RealBridge_CAN2RxCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t buf[8];
    if (hcan->Instance == CAN2) {
        uint32_t canId = CAN_Receive_DataFrame(hcan, buf);
        MWReceiver(2, canId, buf);
    }
}

/* ======================== HAL Callback Overrides ======================== */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        Sim2RealBridge_UartRxHandler(uartRxByte);
        HAL_UART_Receive_IT(&huart2, &uartRxByte, 1);
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Sim2RealBridge_CAN1RxCallback(hcan);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Sim2RealBridge_CAN2RxCallback(hcan);
}

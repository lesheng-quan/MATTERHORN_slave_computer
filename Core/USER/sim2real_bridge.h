/**
 * @file    sim2real_bridge.h
 * @brief   12-motor MIT control + BMI088 IMU + Lite3-compatible UART protocol
 * @details This module integrates:
 *          - MW motor SDK for 12 motors (4 legs × 3 joints) on CAN1+CAN2
 *          - BMI088 IMU reading via SPI1 with Mahony attitude estimation
 *          - UART2 communication with Lite3 SerialRobotInterface protocol
 *
 *          Protocol (matches Lite3 serial_robot_interface.hpp):
 *            Frame: 0xAA 0xAA | TYPE | [legId] | PAYLOAD | 0x55 0x55
 *            Downlink (Jetson→STM32): MIT(0x03), ENABLE(0x04), DISABLE(0x05), CLEAR_ERROR(0x06)
 *            Uplink   (STM32→Jetson): Encoder(0x81), Heartbeat(0x82), MIT(0x83), IMU(0x84)
 *
 *          Motor mapping:
 *            FL (motor 0-2):   CAN1 nodeId 0,1,2  — Hip, Thigh, Shank
 *            FR (motor 3-5):   CAN1 nodeId 3,4,5  — Hip, Thigh, Shank
 *            RL (motor 6-8):   CAN2 nodeId 0,1,2  — Hip, Thigh, Shank
 *            RR (motor 9-11):  CAN2 nodeId 3,4,5  — Hip, Thigh, Shank
 *
 *          MIT command per leg (66 bytes):
 *            AA AA | 03 | legId | 3×(pos vel kp kd torque)float32 | 55 55
 *
 *          IMU feedback 0x84 (41 bytes):
 *            AA AA | 84 | rpy[3] gyro[3] acc[3]float32 | 55 55
 *            Units: deg, deg/s, m/s^2 (matching Lite3 Stm32ImuSource)
 */

#ifndef __SIM2REAL_BRIDGE_H
#define __SIM2REAL_BRIDGE_H

#include "stm32f4xx_hal.h"
#include "MWMotor.h"
#include "CANDrive.h"
#include "bmi088.h"
#include "mahony_filter.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== Motor Configuration ======================== */
#define MOTOR_TOTAL_NUM         12
#define LEG_MOTOR_NUM           3
#define LEG_NUM                 4

/* Leg IDs (matching Lite3 SendMitCommand leg order: FL=0, FR=1, RL=2, RR=3) */
typedef enum {
    LEG_FL = 0,
    LEG_FR = 1,
    LEG_RL = 2,
    LEG_RR = 3
} LegID;

/* Joint indices within a leg (matching Lite3: hip=0, thigh=1, knee=2) */
typedef enum {
    LEG_JOINT_HIP   = 0,
    LEG_JOINT_THIGH = 1,
    LEG_JOINT_SHANK = 2
} LegJoint;

/* ======================== UART Protocol Definitions ======================== */

/* Frame delimiters (matching Lite3 serial_robot_interface.hpp) */
#define UART_FRAME_HEADER_0     0xAA
#define UART_FRAME_HEADER_1     0xAA
#define UART_FRAME_TAIL_0       0x55
#define UART_FRAME_TAIL_1       0x55

/* Downlink command types (Jetson → STM32) */
#define UART_CMD_POSITION       0x01    /**< Position control (unused by Lite3, kept for compatibility) */
#define UART_CMD_TORQUE         0x02    /**< Torque control (unused by Lite3) */
#define UART_CMD_MIT            0x03    /**< MIT control: pos+vel+kp+kd+torque per motor */
#define UART_CMD_ENABLE         0x04    /**< Enable motors (enter closed loop) */
#define UART_CMD_DISABLE        0x05    /**< Disable motors (enter idle) */
#define UART_CMD_CLEAR_ERROR    0x06    /**< Clear motor errors */

/* Uplink feedback types (STM32 → Jetson) */
#define UART_FB_ENCODER         0x81    /**< Encoder feedback: 12×(pos+vel) */
#define UART_FB_HEARTBEAT       0x82    /**< Heartbeat: 12×(error+state+flags+life) */
#define UART_FB_MIT             0x83    /**< MIT feedback: 12×(pos+vel+torque) — used by Lite3 for joint state */
#define UART_FB_IMU             0x84    /**< IMU feedback: rpy[3]+gyro[3]+acc[3] — used by Lite3 for IMU_SOURCE=1 */

/* ======================== UART Frame Sizes ======================== */
#define MIT_CMD_FRAME_SIZE      66      /**< header(2)+type(1)+legId(1)+3*5*float(60)+tail(2) */
#define ENABLE_FRAME_SIZE       6       /**< header(2)+type(1)+legId(1)+tail(2) */
#define MIT_FB_FRAME_SIZE       149     /**< header(2)+type(1)+12*12+tail(2) */
#define IMU_FB_FRAME_SIZE       41      /**< header(2)+type(1)+9*4+tail(2) */
#define ENCODER_FB_FRAME_SIZE   100     /**< header(2)+type(1)+12*8+tail(2) */
#define HEARTBEAT_FB_FRAME_SIZE 89      /**< header(2)+type(1)+12*7+tail(2) */

/* ======================== Watchdog ======================== */
#define WATCHDOG_TIMEOUT_MS     50      /**< Enter damping if no cmd for 50ms */

/* ======================== Data Structures ======================== */

/** Per-motor MIT feedback (from CAN response, matches Lite3 0x83 payload) */
typedef struct {
    float pos;          /**< Current position (rad) */
    float vel;          /**< Current velocity (rad/s) */
    float torque;       /**< Current torque (Nm) */
} MotorMITFeedback;

/** Per-motor heartbeat feedback (matches Lite3 0x82 payload) */
typedef struct {
    uint32_t axisError; /**< Error code */
    uint8_t  state;     /**< Current axis state */
    uint8_t  flags;     /**< Combined error flags */
    uint8_t  life;      /**< Life counter */
} MotorHeartbeat;

/** IMU feedback data (matches Lite3 0x84 payload) */
typedef struct {
    float rpy[3];       /**< Roll, Pitch, Yaw (degrees) — Lite3 converts to rad */
    float gyro[3];      /**< Angular velocity (deg/s) — Lite3 converts to rad/s */
    float acc[3];       /**< Linear acceleration (m/s^2) — Lite3 uses as-is */
} ImuFeedback;

/** Motor mapping entry */
typedef struct {
    uint8_t motorId;    /**< Motor number 0-11 */
    uint8_t busId;      /**< CAN bus ID: 1=CAN1, 2=CAN2 */
    uint8_t nodeId;     /**< Node ID on CAN bus: 0-5 */
    LegID   leg;        /**< Which leg */
    LegJoint joint;     /**< Which joint in leg */
} MotorMapEntry;

/* ======================== Public API ======================== */

/**
 * @brief Initialize the sim2real bridge module
 *        - Register 12 motors with MW SDK
 *        - Initialize CAN1/CAN2 filters and start reception
 *        - Initialize BMI088 IMU and Mahony filter
 *        - Start UART2 receive interrupt
 */
void Sim2RealBridge_Init(void);

/**
 * @brief Main loop update (call at ~500Hz)
 *        - Read BMI088 IMU data
 *        - Update Mahony attitude filter
 *        - Send UART feedback to Jetson (0x83 MIT + 0x84 IMU + 0x81 Encoder + 0x82 Heartbeat)
 *        - Check watchdog timeout
 */
void Sim2RealBridge_Update(void);

/**
 * @brief UART2 RX byte handler (call from HAL_UART_RxCpltCallback)
 * @param byte Received byte
 */
void Sim2RealBridge_UartRxHandler(uint8_t byte);

/**
 * @brief CAN1 RX callback (call from HAL_CAN_RxFifo0MsgPendingCallback)
 * @param hcan CAN handle
 */
void Sim2RealBridge_CAN1RxCallback(CAN_HandleTypeDef *hcan);

/**
 * @brief CAN2 RX callback (call from HAL_CAN_RxFifo1MsgPendingCallback)
 * @param hcan CAN handle
 */
void Sim2RealBridge_CAN2RxCallback(CAN_HandleTypeDef *hcan);

/**
 * @brief Get motor mapping entry
 * @param motorId Motor number 0-11
 * @return Pointer to mapping entry, NULL if invalid
 */
const MotorMapEntry* Sim2RealBridge_GetMotorMap(uint8_t motorId);

#ifdef __cplusplus
}
#endif

#endif /* __SIM2REAL_BRIDGE_H */

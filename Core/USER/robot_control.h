/**
 * @file    robot_control.h
 * @brief   3-motor MIT control + BMI088 IMU + UART communication module
 * @details This module integrates:
 *          - MW motor SDK for 3 motors (nodeId 0,1,2) on CAN1 using MIT control
 *          - BMI088 IMU reading via SPI with Mahony attitude estimation
 *          - UART1 communication protocol with PC for sim2real testing
 *
 *          Sim2Real chain (compatible with Lite3 ONNX policy):
 *            ONNX inference → action → *action_scale + dof_pos_default → qDes
 *            → MIT command(pos=qDes, kp=30, kd=1) → CAN → motor driver PD
 *
 *          Motor mapping:
 *            Motor 1: CAN1, nodeId=0, Hip
 *            Motor 2: CAN1, nodeId=1, Thigh
 *            Motor 3: CAN1, nodeId=2, Shank
 *
 *          UART protocol (aligned with SIM2REAL_DESIGN.md):
 *            Frame: 0xAA 0x55 LEN TYPE SEQ PAYLOAD CRC16 0x0D 0x0A
 *            Downlink (PC→STM32): MIT cmd, enable, disable, clear error
 *            Uplink (STM32→PC): motor+IMU state, heartbeat
 */

#ifndef __ROBOT_CONTROL_H
#define __ROBOT_CONTROL_H

#include "stm32f4xx_hal.h"
#include "MWMotor.h"
#include "bmi088.h"
#include "mahony_filter.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== Motor Configuration ======================== */
#define MOTOR_NUM               3       /**< Number of motors (single leg) */
#define MOTOR_BUS_ID            1       /**< CAN1 bus ID in MW SDK */
#define MIT_DEFAULT_KP          30.0f   /**< Default MIT kp (matches Lite3 policy) */
#define MIT_DEFAULT_KD          1.0f    /**< Default MIT kd (matches Lite3 policy) */

/* Default joint positions (turns) — matches Lite3 dof_pos_default_robot */
#define HIP_DEFAULT_POS         0.0f
#define THIGH_DEFAULT_POS      -0.65f
#define SHANK_DEFAULT_POS       1.3f

/* Joint action scales (matches Lite3 action_scale_robot for FL leg) */
#define HIP_ACTION_SCALE        0.125f
#define THIGH_ACTION_SCALE      0.25f
#define SHANK_ACTION_SCALE      0.25f

/* ======================== UART Protocol Definitions ======================== */

/* Frame delimiters */
#define UART_FRAME_HEADER_0     0xAA
#define UART_FRAME_HEADER_1     0x55
#define UART_FRAME_TAIL_0       0x0D
#define UART_FRAME_TAIL_1       0x0A

/* Downlink command types (PC → STM32) */
#define UART_CMD_MIT_CONTROL    0x01    /**< MIT control: 3 motors × 20 bytes */
#define UART_CMD_ENABLE         0x02    /**< Enable motors (enter closed loop) */
#define UART_CMD_DISABLE        0x03    /**< Disable motors (enter idle) */
#define UART_CMD_CLEAR_ERROR    0x04    /**< Clear motor errors */
#define UART_CMD_SET_MODE       0x05    /**< Set control mode (2 bytes payload) */

/* Uplink feedback types (STM32 → PC) */
#define UART_FB_STATE           0x81    /**< Motor+IMU state feedback */
#define UART_FB_HEARTBEAT       0x82    /**< Heartbeat feedback */

/* ======================== Watchdog ======================== */
#define WATCHDOG_TIMEOUT_MS     50      /**< Enter damping if no cmd for 50ms */

/* ======================== Data Structures ======================== */

/** Per-motor MIT feedback (from CAN response) */
typedef struct {
    float pos;          /**< Current position (turns) */
    float vel;          /**< Current velocity (turns/s) */
    float torque;       /**< Current torque (Nm) */
} MotorMITFeedback;

/** Per-motor heartbeat feedback */
typedef struct {
    uint32_t axisError; /**< Error code */
    uint8_t  state;     /**< Current axis state */
    uint8_t  flags;     /**< Combined error flags */
} MotorHeartbeat;

/** IMU feedback data */
typedef struct {
    float rpy[3];       /**< Roll, Pitch, Yaw (degrees) */
    float gyro[3];      /**< Angular velocity (deg/s) */
    float acc[3];       /**< Linear acceleration (m/s^2) */
} ImuFeedback;

/** Complete robot state for UART feedback */
typedef struct {
    uint32_t tick;                      /**< System tick (ms) */
    MotorMITFeedback motor[MOTOR_NUM];  /**< 3 motors MIT feedback */
    MotorHeartbeat   heartbeat[MOTOR_NUM]; /**< 3 motors heartbeat */
    ImuFeedback      imu;               /**< IMU data */
    uint8_t          status;            /**< System status flags */
} RobotState;

/* System status flag bits */
#define STATUS_IMU_OK       0x01
#define STATUS_CAN_OK       0x02
#define STATUS_MOTORS_ENABLED 0x04
#define STATUS_WATCHDOG     0x08

/* ======================== Public API ======================== */

/**
 * @brief Initialize robot control module
 *        - Register 3 motors with MW SDK
 *        - Initialize CAN1 filter and start reception
 *        - Configure motors for MIT mode and enter closed loop
 *        - Initialize BMI088 IMU
 *        - Start UART1 receive interrupt
 */
void RobotControl_Init(void);

/**
 * @brief Main loop update function (call at ~500Hz)
 *        - Read BMI088 IMU data
 *        - Update Mahony attitude filter
 *        - Send UART feedback to PC
 *        - Check watchdog timeout
 */
void RobotControl_Update(void);

/**
 * @brief UART1 RX byte handler (call from HAL_UART_RxCpltCallback)
 * @param byte Received byte
 */
void RobotControl_UartRxHandler(uint8_t byte);

/**
 * @brief CAN1 RX callback (call from HAL_CAN_RxFifo0MsgPendingCallback)
 * @param hcan CAN handle
 */
void RobotControl_CAN1RxCallback(CAN_HandleTypeDef *hcan);

/**
 * @brief Send MIT control command to all 3 motors
 * @param mit Array of 3 MW_MIT_CTRL structures
 */
void RobotControl_SendMIT(MW_MIT_CTRL mit[MOTOR_NUM]);

/**
 * @brief Enable all 3 motors (enter closed loop)
 */
void RobotControl_EnableMotors(void);

/**
 * @brief Disable all 3 motors (enter idle)
 */
void RobotControl_DisableMotors(void);

/**
 * @brief Clear errors on all 3 motors
 */
void RobotControl_ClearMotorErrors(void);

/**
 * @brief Get current robot state (read-only)
 * @return Pointer to internal RobotState structure
 */
const RobotState* RobotControl_GetState(void);

/**
 * @brief Compute goal position from ONNX action output
 *        goal = action * action_scale + dof_pos_default
 *        This is the sim2real bridge function.
 * @param action    Array of 3 action values (from ONNX policy)
 * @param goal_pos  Output array of 3 goal positions (turns)
 */
void RobotControl_ActionToGoalPos(const float action[3], float goal_pos[3]);

#ifdef __cplusplus
}
#endif

#endif /* __ROBOT_CONTROL_H */

/**
 * @file    robot_motor.h
 * @brief   四足机器人12电机CAN收发函数库
 * @details 基于MW电机SDK协议，控制12个电机(编号1-12)
 *          电机分配: 1-3左前腿, 4-6右前腿, 7-9左后腿, 10-12右后腿
 *          CAN1控制1-6号电机, CAN2控制7-12号电机
 *          UART1用于与上位机通信
 */

#ifndef __ROBOT_MOTOR_H
#define __ROBOT_MOTOR_H

#include "main.h"
#include "MWMotor.h"
#include "CANDrive.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 电机编号与腿部分配 ======================== */
#define MOTOR_TOTAL_NUM         12
#define LEG_MOTOR_NUM           3
#define LEG_NUM                 4

/* 腿部编号 */
typedef enum {
    LEG_FL = 0,     // 左前腿 (电机1,2,3)
    LEG_FR = 1,     // 右前腿 (电机4,5,6)
    LEG_RL = 2,     // 左后腿 (电机7,8,9)
    LEG_RR = 3      // 右后腿 (电机10,11,12)
} LegID;

/* 每条腿内电机位置 */
typedef enum {
    LEG_JOINT_HIP   = 0,   // 髋关节 (编号最小，优先级最高)
    LEG_JOINT_THIGH = 1,   // 大腿
    LEG_JOINT_SHANK = 2    // 小腿
} LegJoint;

/* ======================== 控制模式定义 ======================== */
typedef enum {
    ROBOT_CTRL_POSITION = 0,    // 位置模式
    ROBOT_CTRL_TORQUE   = 1,    // 力矩模式
    ROBOT_CTRL_MIT      = 2     // MIT控制模式
} RobotCtrlMode;

/* ======================== UART协议定义 ======================== */
/* 帧格式: 帧头(2) + 类型(1) + 腿ID(1) + 数据(N) + 帧尾(2) */

#define UART_FRAME_HEADER_0     0xAA
#define UART_FRAME_HEADER_1     0xAA
#define UART_FRAME_TAIL_0       0x55
#define UART_FRAME_TAIL_1       0x55

/* 上位机->MCU 命令类型 */
#define UART_CMD_POSITION       0x01    // 位置控制(整条腿)
#define UART_CMD_TORQUE         0x02    // 力矩控制(整条腿)
#define UART_CMD_MIT            0x03    // MIT控制(整条腿)
#define UART_CMD_ENABLE         0x04    // 使能电机(整条腿)
#define UART_CMD_DISABLE        0x05    // 失能电机(整条腿)
#define UART_CMD_CLEAR_ERROR    0x06    // 清除错误(整条腿)
#define UART_CMD_SET_MODE       0x07    // 设置控制模式(整条腿)

/* MCU->上位机 反馈类型 */
#define UART_FEEDBACK_ENCODER   0x81    // 编码器反馈(12个电机)
#define UART_FEEDBACK_HEARTBEAT 0x82    // 心跳反馈(12个电机)
#define UART_FEEDBACK_MIT       0x83    // MIT模式反馈(12个电机)

/* ======================== 单个电机控制数据结构 ======================== */

/* 位置模式控制数据 */
typedef struct {
    float pos;          // 目标位置 (turns)
    int16_t velFF;      // 速度前馈 (0.001 turns/s)
    int16_t torqueFF;   // 力矩前馈 (0.001 Nm)
} PositionCmd;

/* 力矩模式控制数据 */
typedef struct {
    float torque;       // 目标力矩 (Nm)
} TorqueCmd;

/* MIT模式控制数据 */
typedef struct {
    float pos;          // 目标位置 (turns)
    float vel;          // 速度前馈 (turns/s)
    float kp;           // 比例系数
    float kd;           // 微分系数
    float torque;       // 前馈力矩 (Nm)
} MITCmd;

/* 单条腿控制命令 (3个电机) */
typedef struct {
    LegID leg;                  // 腿编号
    RobotCtrlMode ctrlMode;     // 控制模式
    union {
        PositionCmd pos[LEG_MOTOR_NUM];     // 3个电机位置数据
        TorqueCmd   torque[LEG_MOTOR_NUM];  // 3个电机力矩数据
        MITCmd      mit[LEG_MOTOR_NUM];     // 3个电机MIT数据
    };
} LegCtrlCmd;

/* ======================== 电机反馈数据结构 ======================== */

/* 单个电机编码器反馈 */
typedef struct {
    float posEstimate;      // 位置估计 (turns)
    float velEstimate;      // 速度估计 (turns/s)
} MotorEncoderFeedback;

/* 单个电机心跳反馈 */
typedef struct {
    uint32_t axisError;     // 错误码
    uint8_t  currentState;  // 当前状态
    uint8_t  errorFlags;    // 错误标志
    uint8_t  life;          // 生命值
} MotorHeartbeatFeedback;

/* 单个电机MIT反馈 */
typedef struct {
    float pos;              // 当前位置
    float vel;              // 当前速度
    float torque;           // 当前力矩
} MotorMITFeedback;

/* 12个电机完整反馈 */
typedef struct {
    MotorEncoderFeedback encoder[MOTOR_TOTAL_NUM];
    MotorHeartbeatFeedback heartbeat[MOTOR_TOTAL_NUM];
    MotorMITFeedback mit[MOTOR_TOTAL_NUM];
} RobotMotorFeedback;

/* ======================== 电机映射表 ======================== */

/* 电机编号到总线ID和节点ID的映射 */
typedef struct {
    uint8_t motorId;    // 电机编号 1-12
    uint8_t busId;      // 总线ID: 1=CAN1, 2=CAN2
    uint8_t nodeId;     // 节点ID: 0-5
    LegID   leg;        // 所属腿部
    LegJoint joint;     // 腿内关节位置
} MotorMapEntry;

/* ======================== 公开API ======================== */

/**
 * @brief  初始化机器人电机控制模块
 *         注册12个电机, 初始化CAN滤波器, 启动CAN接收, 启动UART接收
 */
void RobotMotor_Init(void);

/**
 * @brief  UART1中断中调用, 解析上位机命令
 *         收到完整帧后按优先级通过CAN发送
 * @param  byte 接收到的单个字节
 */
void RobotMotor_UartRxHandler(uint8_t byte);

/**
 * @brief  主循环中调用, 发送12个电机反馈数据给上位机
 */
void RobotMotor_SendFeedback(void);

/**
 * @brief  发送单条腿的控制命令(按优先级发送)
 * @param  cmd 腿控制命令指针
 */
void RobotMotor_SendLegCmd(LegCtrlCmd *cmd);

/**
 * @brief  使能指定腿的3个电机(进入闭环)
 * @param  leg 腿编号
 */
void RobotMotor_EnableLeg(LegID leg);

/**
 * @brief  失能指定腿的3个电机(进入空闲)
 * @param  leg 腿编号
 */
void RobotMotor_DisableLeg(LegID leg);

/**
 * @brief  清除指定腿3个电机的错误
 * @param  leg 腿编号
 */
void RobotMotor_ClearLegErrors(LegID leg);

/**
 * @brief  获取电机映射信息
 * @param  motorId 电机编号 1-12
 * @return 电机映射表条目指针
 */
const MotorMapEntry* RobotMotor_GetMotorMap(uint8_t motorId);

/**
 * @brief  获取电机反馈数据
 * @return 反馈数据指针
 */
const RobotMotorFeedback* RobotMotor_GetFeedback(void);

/**
 * @brief  CAN接收回调, 在HAL_CAN_RxFifo0MsgPendingCallback中调用
 * @param  hcan CAN句柄
 */
void RobotMotor_CAN1RxCallback(CAN_HandleTypeDef *hcan);

/**
 * @brief  CAN2接收回调, 在HAL_CAN_RxFifo1MsgPendingCallback中调用
 * @param  hcan CAN句柄
 */
void RobotMotor_CAN2RxCallback(CAN_HandleTypeDef *hcan);

/* ======================== 外部变量 ======================== */
extern CAN_HandleTypeDef hcan1;
#ifdef CAN2
extern CAN_HandleTypeDef hcan2;
#endif
extern UART_HandleTypeDef huart1;

#ifdef __cplusplus
}
#endif

#endif /* __ROBOT_MOTOR_H */

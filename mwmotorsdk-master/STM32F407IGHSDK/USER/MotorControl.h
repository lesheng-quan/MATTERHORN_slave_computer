/**
 * @file    MotorControl.h
 * @brief   电机控制模块头文件
 * @details 通过UART1接收电机控制命令，并通过CAN1/CAN2发送给12个电机
 *          CAN1控制1-6号电机，CAN2控制7-12号电机
 */

#ifndef __MOTORCONTROL_H
#define __MOTORCONTROL_H

#include "main.h"
#include "CANDrive.h"
#include "MWMotor.h"

/* 电机总数 */
#define MOTOR_TOTAL_NUM     12

/* CAN1控制的电机数量 */
#define CAN1_MOTOR_NUM      6

/* CAN2控制的电机数量 */
#define CAN2_MOTOR_NUM      6

/* 电机名称最大长度 */
#define MOTOR_NAME_MAX_LEN  16

/* 控制模式枚举 */
typedef enum {
    CTRL_MODE_SPEED = 0,        // 速度控制
    CTRL_MODE_TORQUE = 1,       // 力矩控制
    CTRL_MODE_POSITION = 2,     // 位置控制
    CTRL_MODE_MIT = 3           // MIT控制模式
} MotorCtrlMode;

/* 电机控制命令结构体 */
typedef struct {
    uint8_t motorId;            // 电机ID (1-12)
    MotorCtrlMode ctrlMode;     // 控制模式
    float speed;                // 速度值 (turns/s)
    float torque;               // 力矩值 (Nm)
    float position;             // 位置值 (turns)
    float mitKp;                // MIT模式Kp
    float mitKd;                // MIT模式Kd
    float mitVelFF;             // MIT模式速度前馈
    float mitTorqueFF;          // MIT模式力矩前馈
} MotorCtrlCmd;

/* 电机信息结构体 */
typedef struct {
    char name[MOTOR_NAME_MAX_LEN];  // 电机名称
    uint8_t id;                     // 电机ID (1-12)
    uint8_t busId;                  // 总线ID (1=CAN1, 2=CAN2)
    uint8_t nodeId;                 // 节点ID (CAN1:0-5, CAN2:0-5)
    MW_MOTOR_DATA motorData;        // 电机数据
    MW_MOTOR_ACCESS_INFO accessInfo; // 电机访问信息
} MotorInfo;

/* 初始化电机控制模块 */
void MotorControl_Init(void);

/* UART接收回调函数 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

/* 处理串口接收到的数据 */
void MotorControl_ProcessUartData(uint8_t *data, uint16_t len);

/* 发送电机控制命令 */
void MotorControl_SendCmd(MotorCtrlCmd *cmd);

/* 获取电机信息 */
MotorInfo* MotorControl_GetMotorInfo(uint8_t motorId);

/* 设置电机名称 */
void MotorControl_SetMotorName(uint8_t motorId, const char *name);

/* 使能UART接收中断 */
void MotorControl_StartUartReceive(void);

/* 外部变量声明 */
extern UART_HandleTypeDef huart1;
extern MotorInfo motorList[MOTOR_TOTAL_NUM];

#endif /* __MOTORCONTROL_H */

#ifndef __LEG_MOTOR_CONTROL_H__
#define __LEG_MOTOR_CONTROL_H__

#include "stm32f4xx_hal.h"
#include "MWMotor.h"

// 接收协议中包含三个电机的位置数据结构
typedef struct {
    float pos[3];
} LegPosGroup_t;

// 用于存储6个电机的目标位置
typedef struct {
    float left_leg_pos[3];  // 左腿：ID 0, 1, 2 （对应CAN1）
    float right_leg_pos[3]; // 右腿：ID 3, 4, 5 （对应CAN2）
} RobotLegsPos_t;

extern RobotLegsPos_t g_robot_legs_pos;

// 系统初始化，应该在main函数中被调用
void LegMotorControl_Init(void);

// 串口或CAN接收到一组（3个）电机位置时的处理函数
// is_left: 1表示左腿组(ID 0,1,2), 0表示右腿组(ID 3,4,5)
void LegMotorControl_ReceiveGroup(uint8_t is_left, LegPosGroup_t *group);

// 包含通过CAN/串口接收整个协议包并解包执行的示例函数
// 调用这个函数更新位置环控制
void LegMotorControl_Update(void);

#endif

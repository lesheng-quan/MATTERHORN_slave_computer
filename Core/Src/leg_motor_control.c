#include "leg_motor_control.h"
#include "CANDrive.h"
#include "usart.h"
#include <string.h>

/* 左腿电机对应CAN1，右腿电机对应CAN2 */
#define BUS_LEFT  0  // CAN1 对应的 MWMotor 内部 busId, 一般使用 0
#define BUS_RIGHT 1  // CAN2 对应的 MWMotor 内部 busId, 一般使用 1

RobotLegsPos_t g_robot_legs_pos = {0};

/* 可以在这里添加您的MWRegisterMotor相关的注册过程，如果需要 */
void LegMotorControl_Init(void) {
    // 注册电机，或设置初始参数
    // ...
    
    // 给所有电机设置成位置控制模式
    for(int i = 0; i < 3; i++) {
        MWSetControllerMode(BUS_LEFT, i, MW_POSITION_CONTROL, MW_POSITION_FILTERING_INPUT);
        MWSetControllerMode(BUS_RIGHT, i + 3, MW_POSITION_CONTROL, MW_POSITION_FILTERING_INPUT);
        
        MWSetAxisState(BUS_LEFT, i, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        MWSetAxisState(BUS_RIGHT, i + 3, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    }
}

/* 接收到来自UART或CAN的一组3个电机位置请求后调用的函数 */
void LegMotorControl_ReceiveGroup(uint8_t is_left, LegPosGroup_t *group) {
    if(group == NULL) return;
    
    if(is_left) {
        // 左腿组位置 (CAN1, ID: 0 1 2)
        for(int i = 0; i < 3; i++) {
            g_robot_legs_pos.left_leg_pos[i] = group->pos[i];
            
            // 下发至左腿对应电机
            MWPosControl(BUS_LEFT,   // CAN1
                         i,          // 节点ID (0, 1, 2)
                         group->pos[i], 
                         0,          // 速度前馈
                         0);         // 扭矩前馈
        }
    } else {
        // 右腿组位置 (CAN2, ID: 3 4 5)
        for(int i = 0; i < 3; i++) {
            g_robot_legs_pos.right_leg_pos[i] = group->pos[i];
            
            // 下发至右腿对应电机
            MWPosControl(BUS_RIGHT,  // CAN2
                         i + 3,      // 节点ID (3, 4, 5)
                         group->pos[i], 
                         0,          // 速度前馈
                         0);         // 扭矩前馈
        }
    }
}

/* UART 或 CAN 解析并处理位置协议示例 */
// 假设协议头为 0xAA，接着1个字节分辨左右(1为左，0为右)
// 然后是 12 字节的数据(3个 float 类型)，最后1个字节校验
void LegMotorControl_ParseBuffer(uint8_t *rx_buf, uint16_t len) {
    if(len >= 14 && rx_buf[0] == 0xAA) {
        uint8_t is_left = rx_buf[1];
        LegPosGroup_t group;
        memcpy(&group, &rx_buf[2], sizeof(LegPosGroup_t));
        
        LegMotorControl_ReceiveGroup(is_left, &group);
    }
}

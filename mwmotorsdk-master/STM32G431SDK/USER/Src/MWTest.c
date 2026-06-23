#include "MWTest.h"

/* 电机数据接收 */
MW_MOTOR_DATA MWtestData;
/* 电机登记数据 */
MW_MOTOR_ACCESS_INFO MWtest = {.busId = 1, 
                               .nodeId = 0, 
                               .motorData = &MWtestData, 
                               .sender = MotorBusSend, 
                               .notifier = MotorNotice};
/* ENDPOINT测试数据 */
MW_ENDPOINT endPointTest = {.opcode = MW_ENDPOINT_OPCODE_WRITE, 
                            .id = 95, 
                            .type = MW_ENDPOINT_DATA_TYPE_FLOAT,
                            .data.floatData = 50.0};

/* 用户自创建总线发送函数 */
void MotorBusSend(uint8_t busId, uint8_t can_id, uint8_t *data, uint8_t dataSize) {
    if(busId == 0x001) CAN_Send_StdDataFrame(&hfdcan1, can_id, data);
}

/* 用户自创建总线消息函数 */
void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    if(busId == 0x001) return;
}                            

void MWFunctionTest(void) {
    /* 电机总线创建 */
    MWRegisterMotor(MWtest);
    /* 写入线电流最大值 */
    MWRxTxSdo(1, 0, endPointTest);
    /* 电机上电校准 */
    MWSetAxisState(1, 0, MW_AXIS_STATE_MOTOR_CALIBRATION);
    HAL_Delay(100);
    while(MWtest.motorData->heartBeat.currentState == MW_AXIS_STATE_MOTOR_CALIBRATION)
        HAL_Delay(10);
    MWSetAxisState(1, 0, MW_AXIS_STATE_ENCODER_OFFSET_CALIBRATION);
    HAL_Delay(100);
    while(MWtest.motorData->heartBeat.currentState == MW_AXIS_STATE_ENCODER_OFFSET_CALIBRATION)
        HAL_Delay(10);
#if MODE_TEST == 1    
    /* 设置模式为位置滤波控制模式 */
    MWSetControllerMode(1, 0, MW_POSITION_CONTROL, MW_POSITION_FILTERING_INPUT);
    /* 设置惯量值为0 */
    MWSetTrajInertia(1, 0, 0);
    /* 进入闭环控制状态 */
    MWSetAxisState(1, 0, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    HAL_Delay(10);
    /* 输入控制位置 */
    MWPosControl(1, 0, 10, 0, 0);
#elif MODE_TEST == 2    
    /* 设置模式为斜坡速度控制模式 */
    MWSetControllerMode(1, 0, MW_VELOCITY_CONTROL, MW_RAMP_RATE_INPUT);
    /* 进入闭环控制状态 */
    MWSetAxisState(1, 0, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    /* 输入控制速度 */
    MWVelControl(1, 0, 10, 0);
#endif
}

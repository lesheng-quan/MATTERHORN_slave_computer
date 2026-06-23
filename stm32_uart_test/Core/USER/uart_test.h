/**
 * @file uart_test.h
 * @brief UART1 接收测试模块 —— 模拟 MIT 电机反馈 (注入式)
 *
 * === 集成步骤 (只需修改 2 个文件) ===
 *
 * [1] Core/Src/main.c:
 *     添加 #include "uart_test.h"
 *     在 /* USER CODE BEGIN 2 */ 中添加:
 *       MX_USART1_UART_Init();
 *       UartTest_Init();
 *     在 while(1) 循环内顶部添加:
 *       UartTest_Update();
 *
 * [2] Core/USER/sim2real_bridge.c:
 *     添加 #include "uart_test.h"
 *     在 HAL_UART_RxCpltCallback 的 USART1 分支中:
 *       UartTest_RxHandler(uartRxByte);  // ← 添加这行
 *     在 HAL_UART_TxCpltCallback (如有) 的 USART1 分支中:
 *       UartTest_TxHandler(huart);
 *
 * === 独立测试 (替换 sim2real_bridge) ===
 *     注释掉 Sim2RealBridge_Init/Update，用 UartTest_Init/Update 替换。
 */

#ifndef UART_TEST_H
#define UART_TEST_H

#include <stdint.h>
#include "main.h"   /* for UART_HandleTypeDef */

#ifdef __cplusplus
extern "C" {
#endif

void UartTest_Init(void);
void UartTest_Update(void);

/** @brief 在 HAL_UART_RxCpltCallback 中每收到1字节调用 */
void UartTest_RxHandler(uint8_t byte);

/** @brief 在 HAL_UART_TxCpltCallback 中调用 (用于清除发送忙标志) */
void UartTest_TxHandler(UART_HandleTypeDef *huart);

/* 统计查询 */
uint32_t UartTest_GetRxCount(void);
uint32_t UartTest_GetTxCount(void);
uint32_t UartTest_GetCrcErrCount(void);

#ifdef __cplusplus
}
#endif

#endif

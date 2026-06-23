# STM32 UART 接收测试 — 模拟电机反馈

验证 PC 端 `keyboard_uart` 工具 ↔ STM32 UART1 双向通讯。

## 核心原理

```
 PC (keyboard_uart)                     STM32 (本模块)
       │                                      │
       ├── AA 55 键盘速度帧 ──────────────▶  UART1 RX (sim2real_bridge 回调)
       │                                      │ → UartTest_RxHandler(byte)
       │                                      │ → 状态机解析 + CRC16 校验
       │                                      │
       │  ◀────── AA AA MIT 电机帧 ────────│  UartTest_Update() 发送固定值
       │  ◀────── AA AA 心跳帧 (500ms) ───│  周期性心跳
```

## 集成步骤（修改 2 个文件）

### 第 1 步：复制文件

```bash
cd /home/quanle/cubeproject/MATTORHORN_CAN1

# 协议头文件
cp stm32_uart_test/Core/Inc/frame_protocol.h  Core/Inc/

# 测试模块
cp stm32_uart_test/Core/USER/uart_test.h      Core/USER/
cp stm32_uart_test/Core/USER/uart_test.c      Core/USER/
```

### 第 2 步：修改 `Core/Src/main.c`

在文件顶部 Include 区域添加:
```c
/* USER CODE BEGIN Includes */
#include "sim2real_bridge.h"
#include "uart_test.h"          // ← 添加
/* USER CODE END Includes */
```

在初始化区域添加 (找到 `/* USER CODE BEGIN 2 */`):
```c
  /* USER CODE BEGIN 2 */
  MX_USART1_UART_Init();        // ← 添加: 初始化 UART1 (1.5M, PA9/PA10)
  Sim2RealBridge_Init();
  UartTest_Init();              // ← 添加: 启动测试模块
  /* USER CODE END 2 */
```

在主循环中添加 (找到 while(1)):
```c
  while (1)
  {
    UartTest_Update();          // ← 添加: 处理接收 + 心跳发送
    Sim2RealBridge_Update();
    HAL_Delay(2);
  }
```

### 第 3 步：修改 `Core/USER/sim2real_bridge.c`

在文件顶部添加 include (约 line 25 附近，USER CODE 区域):
```c
/* USER CODE BEGIN Includes */
#include "uart_test.h"          // ← 添加
/* USER CODE END Includes */
```

找到 `HAL_UART_RxCpltCallback` (约 line 562)，改为:
```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        UartTest_RxHandler(uartRxByte);                 // ← 添加: 字节喂给测试模块
        Sim2RealBridge_UartRxHandler(uartRxByte);       // 保留原有处理 (可共存)
        HAL_UART_Receive_IT(&huart1, &uartRxByte, 1);
    }
}
```

找到 `HAL_UART_TxCpltCallback` (如果没有则创建)，添加:
```c
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    UartTest_TxHandler(huart);  // ← 清除测试模块发送忙标志
}
```

### 第 4 步：更新 CMake 编译列表

编辑顶层 `CMakeLists.txt`，在 `target_sources` 中添加 `uart_test.c`:

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Additional user sources
    Core/USER/uart_test.c                              # ← 添加
)
```

并在 `target_include_directories` 中确保 `Core/USER` 在搜索路径中（如果还没的话）:
```cmake
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Additional user include paths
    Core/USER                                           # ← 确保存在
)
```

### 第 5 步：编译烧录

```bash
cd /home/quanle/cubeproject/MATTORHORN_CAN1/build
cmake .. && make -j$(nproc)
# 烧录 (根据你的调试器):
# ST-Link:  st-flash write MATTORHORN_CAN1.bin 0x08000000
# OpenOCD:  openocd -f board/stm32f4discovery.cfg ...
```

## PC 端测试

```bash
cd /home/quanle/RC_MATTHORN/tools/keyboard_uart/build
./keyboard_uart /dev/ttyUSB0
```

**预期仪表盘显示:**
- 12 个电机固定值: pos ≈ 0.0/±0.8/±1.5, vel = 0, torque ≈ ±1.5/±3.0
- Heartbeat life 值递增
- 上行链路 ● 正常
- TX 帧数每 20ms 递增（PC 50Hz 发送），RX 帧数相应递增

## 独立测试模式（可选）

如果不想同时运行 sim2real_bridge，可以在 `main.c` 中:
```c
// 注释掉
// Sim2RealBridge_Init();
// Sim2RealBridge_Update();

// 只保留测试模块
UartTest_Init();
UartTest_Update();
```

并在 `sim2real_bridge.c` 的 `HAL_UART_RxCpltCallback` 中注释掉:
```c
// Sim2RealBridge_UartRxHandler(uartRxByte);  // 暂时禁用
```

## 自定义模拟数据

编辑 `Core/USER/uart_test.c` 中的数组:

```c
// 电机索引:
//   FL(0-2): 前左髋 / 前左大腿 / 前左小腿
//   FR(3-5): 前右髋 / 前右大腿 / 前右小腿
//   RL(6-8): 后左髋 / 后左大腿 / 后左小腿
//   RR(9-11):后右髋 / 后右大腿 / 后右小腿

static const float SIM_POSITIONS[12] = { ... };   // rad
static const float SIM_VELOCITIES[12] = { ... };   // rad/s
static const float SIM_TORQUES[12]   = { ... };    // Nm
```

## 文件说明

| 文件 | 目的 |
|------|------|
| `Core/Inc/frame_protocol.h` | AA 55/AA AA 协议、CRC16、解析器、帧组装 — 纯头文件 |
| `Core/USER/uart_test.h` | 测试模块 API |
| `Core/USER/uart_test.c` | 测试模块实现 (无 HAL 回调冲突) |

## 故障排查

| 现象 | 检查项 |
|------|--------|
| 编译报错 `huart1` 未定义 | 确认 `usart.h` 被包含 |
| 仪表盘 ● 无数据 | 检查 PA9(TX)/PA10(RX) 接线，确认 `MX_USART1_UART_Init()` 已调用 |
| CRC 错误增长 | 波特率不一致，确认 PC 端也用 1.5M |
| sim2real_bridge 不工作 | 检查是否误注释了 `Sim2RealBridge_UartRxHandler` |
| 编译找不到 uart_test.c | 确认已在 cmake/stm32cubemx/CMakeLists.txt 中添加 |

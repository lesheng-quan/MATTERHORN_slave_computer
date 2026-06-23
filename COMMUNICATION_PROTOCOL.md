# MATTORHORN_CAN1 通讯协议与STM32配置手册

> **项目**: 12电机四足机器人 Sim2Real 通讯桥接固件  
> **MCU**: STM32F407IEHx (UFBGA176)  
> **IDE**: STM32CubeMX 6.15.0 / FW_F4 V1.28.3  
> **工具链**: CMake + GCC (Ninja)  
> **日期**: 2026-06-23

---

## 目录

1. [系统架构](#1-系统架构)
2. [STM32 硬件配置](#2-stm32-硬件配置)
3. [上位机 → STM32: UART2 下行通讯](#3-上位机--stm32-uart2-下行通讯)
4. [STM32 → 电机: CAN 总线通讯](#4-stm32--电机-can-总线通讯)
5. [电机 → STM32: CAN 上行反馈](#5-电机--stm32-can-上行反馈)
6. [STM32 → 上位机: UART2 上行反馈](#6-stm32--上位机-uart2-上行反馈)
7. [电机启动与控制流程详解](#7-电机启动与控制流程详解)
8. [IMU 与姿态估计](#8-imu-与姿态估计)
9. [看门狗与安全机制](#9-看门狗与安全机制)
10. [中断与 NVIC 配置](#10-中断与-nvic-配置)
11. [内存布局](#11-内存布局)
12. [源代码文件结构](#12-源代码文件结构)

---

## 1. 系统架构

```
┌─────────────────┐                    ┌──────────────────────┐                    ┌──────────────────┐
│   上位机 (Jetson) │                    │   STM32F407IEHx       │                    │   12 × MW 电机    │
│   运行 ONNX RL   │  UART2 (1.5Mbps)  │   通讯桥接固件          │  CAN1 (500Kbps)    │   CyberBeast     │
│   Sim2Real Policy│◄──────────────────►│                        │◄──────────────────►│   守护兽电机       │
│                  │  AA AA / 55 55    │   sim2real_bridge      │  CAN2 (500Kbps)    │                  │
│                  │  协议帧             │                        │                    │                  │
└─────────────────┘                    │   ┌────────────────┐   │                    └──────────────────┘
                                       │   │ BMI088 IMU     │   │
                                       │   │ (SPI1, 10.5MHz)│   │
                                       │   └────────────────┘   │
                                       └──────────────────────┘
```

**数据流方向**:
- **下行 (上位机 → STM32 → 电机)**: UART2 接收 MIT 控制指令 → 解析 → CAN1/CAN2 发送至电机
- **上行 (电机 → STM32 → 上位机)**: CAN1/CAN2 接收电机反馈 → 聚合 + IMU 数据 → UART2 发送至上位机

---

## 2. STM32 硬件配置

### 2.1 时钟树

| 参数 | 值 | 说明 |
|------|-----|------|
| 时钟源 | HSI (16MHz) | 内部高速振荡器 |
| PLLM | ÷8 | 16MHz / 8 = 2MHz |
| PLLN | ×168 | 2MHz × 168 = 336MHz |
| PLLP | ÷2 | 336MHz / 2 = 168MHz |
| **SYSCLK** | **168 MHz** | 系统时钟 |
| HCLK | 168 MHz | AHB 总线 (÷1) |
| **APB1** | **42 MHz** | 低速外设总线 (÷4) |
| APB2 | 84 MHz | 高速外设总线 (÷2) |
| Flash Latency | 5 WS | 匹配 168MHz |

### 2.2 外设引脚分配

| 外设 | 引脚 | 功能 | AF | 说明 |
|------|------|------|-----|------|
| **UART2** | PD5 | TX | AF7 | 上位机通讯 (1.5Mbps) |
| | PD6 | RX | AF7 | |
| UART1 | PA9 | TX | AF7 | 保留 (未使用) |
| | PA10 | RX | AF7 | |
| UART6 | PG14 | TX | AF8 | 保留 (未使用) |
| | PG9 | RX | AF8 | |
| **CAN1** | PD0 | RX | AF9 | 电机 0-5 |
| | PD1 | TX | AF9 | |
| **CAN2** | PB5 | RX | AF9 | 电机 6-11 |
| | PB6 | TX | AF9 | |
| **SPI1** | PA7 | MOSI | AF5 | BMI088 IMU |
| | PB4 | MISO | AF5 | |
| | PB3 | SCK | AF5 | |
| IMU_CS_ACC | PA4 | GPIO Out | — | 加速度计片选 |
| IMU_CS_GYRO | PC4 | GPIO Out | — | 陀螺仪片选 |

### 2.3 外设时钟配置

| 外设 | 总线 | 时钟频率 | 配置值 |
|------|------|---------|--------|
| UART2 | APB1 | 42 MHz | Baud = **1,500,000** (1.5Mbps), 8N1 |
| UART1 | APB2 | 84 MHz | Baud = 1,500,000, 8N1 (保留) |
| UART6 | APB2 | 84 MHz | Baud = 115,200, 8N1 (保留) |
| CAN1 | APB1 | 42 MHz | **Prescaler=7, BS1=5TQ, BS2=6TQ, SJW=1TQ** |
| CAN2 | APB1 | 42 MHz | **Prescaler=7, BS1=5TQ, BS2=6TQ, SJW=1TQ** |
| SPI1 | APB2 | 84 MHz | Prescaler/8 = **10.5 MHz** (运行时重配) |

#### CAN 波特率计算

```
CAN 波特率 = APB1_CLK / ((Prescaler+1) × (1 + BS1 + BS2))
          = 42,000,000 / (8 × 12)
          = 42,000,000 / 96
          ≈ 437,500 bps (标称 500Kbps)
```

| 参数 | CAN1 | CAN2 |
|------|------|------|
| Prescaler | 7 | 7 |
| BS1 (TimeSeg1) | 5 TQ | 5 TQ |
| BS2 (TimeSeg2) | 6 TQ | 6 TQ |
| SJW | 1 TQ | 1 TQ |
| 总位时间 | 12 TQ | 12 TQ |
| 标称波特率 | ~500Kbps | ~500Kbps |

### 2.4 CAN 滤波器配置

| 参数 | CAN1 (主CAN) | CAN2 (从CAN) |
|------|-------------|-------------|
| 滤波器编号 | FilterBank 0 | FilterBank 14 |
| SlaveStartFilterBank | 14 | 14 |
| FIFO 分配 | FIFO0 | FIFO1 |
| 滤波器模式 | IdMask (掩码模式) | IdMask (掩码模式) |
| 滤波器位宽 | 32-bit | 32-bit |
| 掩码 | 0x00000000 (接收全部) | 0x00000000 (接收全部) |

> **说明**: CAN2 在 STM32F4 上共享 CAN1 的主时钟。`SlaveStartFilterBank=14` 表示滤波器 0-13 分配给 CAN1，14-27 分配给 CAN2。所有 ID 均被接收（掩码为 0），由 MW SDK 软件层根据 nodeId 过滤。

---

## 3. 上位机 → STM32: UART2 下行通讯

### 3.1 帧格式总览

所有帧使用统一格式（Lite3 兼容协议）:

```
┌──────┬──────┬──────┬───────────┬──────┬──────┐
│ 0xAA │ 0xAA │ TYPE │  PAYLOAD  │ 0x55 │ 0x55 │
│ 帧头0 │ 帧头1 │ 类型 │   数据负载  │ 帧尾0 │ 帧尾1 │
└──────┴──────┴──────┴───────────┴──────┴──────┘
```

- **帧头**: 2 字节 `0xAA 0xAA`
- **帧尾**: 2 字节 `0x55 0x55`
- **类型**: 1 字节命令/反馈类型
- **数据**: 变长负载
- **无 CRC**: 协议层依靠帧头和帧尾定界

### 3.2 下行命令类型 (上位机 → STM32)

| 命令 | TYPE | 帧长度 | 说明 |
|------|------|--------|------|
| **MIT 控制** | `0x03` | 66 字节 | 向一条腿的 3 个电机发送 MIT 参数 |
| **使能电机** | `0x04` | 6 字节 | 进入闭环控制模式 |
| **禁用电机** | `0x05` | 6 字节 | 进入空闲模式 |
| **清除错误** | `0x06` | 6 字节 | 清除电机错误标志 |

### 3.3 MIT 控制帧详解 (0x03)

**完整帧结构 (66 字节)**:

```
偏移  内容
0     0xAA (帧头)
1     0xAA (帧头)
2     0x03 (MIT 命令)
3     legId (腿编号: 0=FL, 1=FR, 2=RL, 3=RR)
4-7   Motor[0] pos   (float32, 单位: rad)
8-11  Motor[0] vel   (float32, 单位: rad/s)
12-15 Motor[0] kp    (float32, 无量纲)
16-19 Motor[0] kd    (float32, 无量纲)
20-23 Motor[0] torque(float32, 单位: Nm)
24-43 Motor[1] (同上 5 个 float32)
44-63 Motor[2] (同上 5 个 float32)
64    0x55 (帧尾)
65    0x55 (帧尾)
```

**每帧发送一条腿 (3 电机)**，上位机需要循环发送 4 帧覆盖 12 个电机:

| 帧序号 | legId | 电机编号 | 腿 |
|--------|-------|---------|-----|
| 1 | 0 | 0, 1, 2 | FL (前左) |
| 2 | 1 | 3, 4, 5 | FR (前右) |
| 3 | 2 | 6, 7, 8 | RL (后左) |
| 4 | 3 | 9, 10, 11 | RR (后右) |

### 3.4 控制命令帧 (0x04 / 0x05 / 0x06)

```
使能/禁用/清除错误帧 (6 字节):

  0xAA | 0xAA | TYPE(0x04/05/06) | legId(0-3) | 0x55 | 0x55
```

- **0x04 (ENABLE)**: 为该腿 3 个电机设置 MIT 输入模式 + 进入闭环控制
- **0x05 (DISABLE)**: 为该腿 3 个电机进入空闲状态
- **0x06 (CLEAR_ERROR)**: 为该腿 3 个电机清除错误标志

### 3.5 UART RX 解析状态机

```
状态转换图:

  PARSE_IDLE ──0xAA──► PARSE_HEADER_2 ──0xAA──► PARSE_DATA
       ▲                                              │
       │                                         收到 0x55
       │                                              │
       └──────────◄──────────◄──────────◄──── PARSE_TAIL_1
                        (收到非0x55或成功解析)    │
                                               收到 0x55 ──► ProcessUartFrame()
```

**关键实现细节**:
- 单字节中断接收 (`HAL_UART_Receive_IT`)，无 DMA
- 接收缓冲区 128 字节（UART_RX_BUF_SIZE）
- 溢出保护：`parseIdx >= 128` 时自动重置
- 最小帧长度检查：5 字节（header+type+tail），带 legId 的帧最小 6 字节

---

## 4. STM32 → 电机: CAN 总线通讯

### 4.1 CAN ID 编码

每个 CAN 帧的标准 ID (11-bit) 编码如下:

```
  Bit 10-5 (6 bits): nodeId  (0-63)
  Bit 4-0  (5 bits): cmdId   (命令类型)

  CAN StdId = (nodeId << 5) | cmdId
```

| 字段 | 位宽 | 范围 | 说明 |
|------|------|------|------|
| nodeId | 6 bits | 0-63 | 电机节点地址 |
| cmdId | 5 bits | 0-31 | MW 命令 ID |

### 4.2 电机映射表

```
┌────────┬────────┬────────┬───────┬──────────┬───────────┐
│ 电机 # │ CAN总线 │ nodeId │  腿   │  关节     │ RC_MATTHORN│
│ 0-index│        │        │       │          │   索引      │
├────────┼────────┼────────┼───────┼──────────┼───────────┤
│   0    │ CAN1   │   0    │  FL   │ Hip (髋) │ FL_HipX   │
│   1    │ CAN1   │   1    │  FL   │ Thigh(大腿)│ FL_HipY  │
│   2    │ CAN1   │   2    │  FL   │ Shank(小腿)│ FL_Knee  │
│   3    │ CAN1   │   3    │  FR   │ Hip      │ FR_HipX   │
│   4    │ CAN1   │   4    │  FR   │ Thigh    │ FR_HipY   │
│   5    │ CAN1   │   5    │  FR   │ Shank    │ FR_Knee   │
├────────┼────────┼────────┼───────┼──────────┼───────────┤
│   6    │ CAN2   │   0    │  RL   │ Hip      │ HL_HipX   │
│   7    │ CAN2   │   1    │  RL   │ Thigh    │ HL_HipY   │
│   8    │ CAN2   │   2    │  RL   │ Shank    │ HL_Knee   │
│   9    │ CAN2   │   3    │  RR   │ Hip      │ HR_HipX   │
│  10    │ CAN2   │   4    │  RR   │ Thigh    │ HR_HipY   │
│  11    │ CAN2   │   5    │  RR   │ Shank    │ HR_Knee   │
└────────┴────────┴────────┴───────┴──────────┴───────────┘
```

**CAN 总线负载分配**:
- **CAN1** (500Kbps): 6 个电机 (0-5)，前腿 FL + FR
- **CAN2** (500Kbps): 6 个电机 (6-11)，后腿 RL + RR

> **注意**: CAN1 和 CAN2 上的 nodeId 各自独立，均从 0 开始。电机通过 `(busId, nodeId)` 二元组唯一标识。

### 4.3 MW Motor 命令集

| cmdId | 命令名 | 说明 | 数据格式 |
|-------|--------|------|---------|
| `0x001` | HEARTBEAT | 心跳/状态反馈 (电机→STM32) | 8 字节 |
| `0x002` | ESTOP | 紧急停止 | 无数据 |
| `0x003` | GET_ERROR | 获取错误码 | byte[0]=errorType |
| `0x004` | RXSDO | 读取端点 | byte[0]=opcode, byte[1-2]=id |
| `0x005` | TXSDO | 写入端点 | byte[0]=opcode, byte[1-2]=id, byte[4-7]=data |
| `0x006` | SET_AXIS_NODE_ID | 设置节点 ID | byte[0]=newNodeId |
| `0x007` | SET_AXIS_STATE | 设置电机状态 | byte[0-3]=state (uint32) |
| **`0x008`** | **MIT_CONTROL** | **MIT 模式控制** | **见下方详解** |
| `0x009` | GET_ENCODER_ESTIMATES | 获取编码器估计值 | 无数据 |
| `0x00B` | SET_CONTROLLER_MODE | 设置控制+输入模式 | byte[0-3]=ctrlMode, byte[4-7]=inputMode |
| `0x018` | CLEAR_ERRORS | 清除错误 | 无数据 |

### 4.4 MIT 控制帧编码 (cmdId = 0x008)

MIT 模式是最核心的控制帧，使用 8 字节 CAN 数据打包 5 个参数:

```
CAN Data[8]:

  Byte 0: pos_high     (位置高 8 位)
  Byte 1: pos_low      (位置低 8 位)
  Byte 2: vel_high_4   (速度高 4 位)
  Byte 3: vel_low_4 + kp_high_4  (速度低4位 << 4 | kp高4位)
  Byte 4: kp_low       (kp 低 8 位)
  Byte 5: kd_high_4    (kd 高 4 位)
  Byte 6: kd_low_4 + torque_high_4  (kd低4位 << 4 | torque高4位)
  Byte 7: torque_low   (torque 低 8 位)
```

**参数编码公式** (float32 → int16):

| 参数 | 范围 | 编码公式 | 分辨率 |
|------|------|---------|--------|
| pos | [-12.5, +12.5] rad | `(pos + 12.5) × 65535 / 25` | 0.00038 rad/bit |
| vel | [-65, +65] rad/s | `(vel + 65) × 4095 / 130` | 0.0317 rad/s/bit |
| kp | [0, 500] | `kp × 4095 / 500` | 0.122 /bit |
| kd | [0, 5] | `kd × 4095 / 5` | 0.00122 /bit |
| torque | [-50, +50] Nm | `(torque + 50) × 4095 / 100` | 0.0244 Nm/bit |

**解码公式** (电机 → STM32, int16 → float32):

| 参数 | 解码公式 |
|------|---------|
| pos | `(raw × 25 / 65535) - 12.5` |
| vel | `(raw × 130 / 4095) - 65` |
| torque | `(raw × 100 / 4095) - 50` |

### 4.5 CAN 发送函数

```c
// CAN1 发送 (电机 0-5)
static void CAN1_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    // 等待 3 个 TX 邮箱全部空闲
    while (!(hcan1.Instance->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan1, canId, data);
}

// CAN2 发送 (电机 6-11)
static void CAN2_Send(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    while (!(hcan2.Instance->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)));
    CAN_Send_StdDataFrame(&hcan2, canId, data);
}
```

> **发送策略**: 轮询等待所有 3 个 TX 邮箱空闲后再发送，避免邮箱满导致的丢帧。临界区保护用于多线程环境。

---

## 5. 电机 → STM32: CAN 上行反馈

### 5.1 CAN 接收流程

```
CAN1/2 中断触发
  → HAL_CAN_IRQHandler()
    → HAL_CAN_RxFifo0MsgPendingCallback()  // CAN1, FIFO0
    → HAL_CAN_RxFifo1MsgPendingCallback()  // CAN2, FIFO1
      → Sim2RealBridge_CAN1RxCallback() / CAN2RxCallback()
        → CAN_Receive_DataFrame()  // 读出 CAN ID + 8 字节数据
        → MWReceiver(busId, canId, data)
          → 根据 cmdId 分发到对应解析函数
```

### 5.2 电机反馈类型

| cmdId | 反馈类型 | 解析函数 | 存储位置 |
|-------|---------|---------|---------|
| `0x001` | 心跳 | `MWHeartbeatRec()` | `motorData.heartBeat` |
| `0x003` | 错误码 | `MWGetMotorErrorRec()` | `motorData.error` |
| `0x004` | 端点数据 | `MWRxSdoRec()` | `motorData.EndpointData` |
| `0x008` | MIT 反馈 | `MWMitControlRec()` | `motorData.motorMIT` |
| `0x009` | 编码器估计 | `MWGetEncoderEstimatesRec()` | `motorData.encoderEstimates` |
| `0x00A` | 编码器计数 | `MWGetEncoderCountRec()` | `motorData.encoderCount` |
| `0x014` | Q 轴电流 | `MWGetIqRec()` | `motorData.iq` |
| `0x017` | 电压电流 | `MWGetBusVoltageCurrentRec()` | `motorData.busVoltCurrent` |
| `0x01C` | 力矩值 | `MWGetTorquesRec()` | `motorData.torques` |
| `0x01D` | 功率值 | `MWGetPowersRec()` | `motorData.powers` |

### 5.3 心跳帧详解 (cmdId = 0x001)

心跳是周期性自动上报的电机状态帧 (FW ≥ 513):

```
CAN Data[8]:

  Byte 0-3: axisError      (uint32, 驱动异常码)
  Byte 4:   currentState   (电机当前状态)
  Byte 5:   ErrorStatus    (位标志):
              bit0: motorErrorFlag
              bit1: encoderErrorFlag
              bit2: controllerErrorFlag
              bit3: ErrorFlag (系统异常)
              bit7: trajectoryDoneFlag
  Byte 7:   life           (生命计数器, 周期性递增)
```

### 5.4 MIT 反馈帧解码 (cmdId = 0x008)

电机在 MIT 模式下会回复当前的 pos/vel/torque:

```
CAN Data[8]:

  Byte 0:    can_id (回显发送时的 nodeId)
  Byte 1-2:  pos_raw    (int16: 位置原始值)
  Byte 3-4:  vel_raw    (int12: 速度原始值, 跨字节)
  Byte 4-5:  torque_raw (int12: 力矩原始值, 跨字节)

解码:
  pos    = (pos_raw    × 25.0  / 65535) - 12.5   // rad
  vel    = (vel_raw    × 130.0 / 4095)  - 65.0   // rad/s
  torque = (torque_raw × 100.0 / 4095)  - 50.0   // Nm
```

---

## 6. STM32 → 上位机: UART2 上行反馈

### 6.1 反馈帧类型

| 反馈类型 | TYPE | 帧长度 | 发送频率 | 用途 |
|---------|------|--------|---------|------|
| **MIT 反馈** | `0x83` | 149 字节 | ~500Hz | 12 电机 pos+vel+torque (主要) |
| **IMU 反馈** | `0x84` | 41 字节 | ~500Hz | RPY + 角速度 + 加速度 |
| 编码器反馈 | `0x81` | 100 字节 | ~500Hz | 12 电机原始编码器 (诊断) |
| 心跳反馈 | `0x82` | 89 字节 | ~500Hz | 12 电机错误/状态/生命值 |

### 6.2 MIT 反馈帧详解 (0x83)

```
帧格式 (149 字节):

  AA AA | 83 | 12 × (pos, vel, torque) float32 | 55 55

电机顺序: 0, 1, 2, ..., 11 (与电机映射表一致)
单位: pos=rad, vel=rad/s, torque=Nm
```

**上位机对应解析代码** (RC_MATTHORN `SerialRobotInterface`):

```cpp
// 从 0x83 帧中提取 joint_pos_[12], joint_vel_[12], joint_tau_[12]
for (int i = 0; i < 12; i++) {
    joint_pos_[i] = payload[i*3 + 0];  // rad
    joint_vel_[i] = payload[i*3 + 1];  // rad/s
    joint_tau_[i] = payload[i*3 + 2];  // Nm
}
```

### 6.3 IMU 反馈帧详解 (0x84)

```
帧格式 (41 字节):

  AA AA | 84 | rpy[3] + gyro[3] + acc[3] float32 | 55 55

  rpy[0-2]:  Roll, Pitch, Yaw   (单位: 度 degree)
  gyro[0-2]: 角速度 X, Y, Z      (单位: 度/秒 deg/s)
  acc[0-2]:  加速度 X, Y, Z      (单位: m/s²)
```

**上位机对应解析** (RC_MATTHORN `Stm32ImuSource`):

```cpp
// 单位转换: deg → rad, deg/s → rad/s, m/s² 保持不变
rpy_rad = rpy_deg × π / 180;
omega_radps = gyro_dps × π / 180;
acc_mps2 = acc_mps2;  // 直接使用
```

### 6.4 心跳反馈帧详解 (0x82)

```
帧格式 (89 字节):

  AA AA | 82 | 12 × (axisError_u32 + state_u8 + flags_u8 + life_u8) | 55 55

每个电机 7 字节:
  axisError: uint32, 驱动异常码
  state:     uint8,  当前轴状态
  flags:     uint8,  错误标志位组合
  life:      uint8,  生命计数器
```

### 6.5 编码器反馈帧 (0x81)

```
帧格式 (100 字节):

  AA AA | 81 | 12 × (posEst_float + velEst_float) | 55 55

诊断用，Lite3 主循环不使用此帧。
```

---

## 7. 电机启动与控制流程详解

### 7.1 初始化流程 (上电 → 就绪)

```
上电/复位
  │
  ├─ 1. HAL_Init()                     // 初始化 HAL 库
  ├─ 2. SystemClock_Config()           // 配置时钟 168MHz (HSI + PLL)
  ├─ 3. MX_GPIO_Init()                 // GPIO 初始化
  ├─ 4. MX_CAN1_Init()                 // CAN1 初始化
  │     ├─ HAL_CAN_Init()              //   HAL 层初始化
  │     ├─ CanFilter_Init(&hcan1)      //   配置滤波器 (接收所有 ID)
  │     ├─ HAL_CAN_Start(&hcan1)       //   启动 CAN1
  │     └─ CAN_IT_RX_FIFO0_MSG_PENDING //   使能 FIFO0 接收中断
  ├─ 5. MX_CAN2_Init()                 // CAN2 初始化 (同上)
  ├─ 6. MX_SPI1_Init()                 // SPI1 初始化 (CubeMX 默认)
  ├─ 7. MX_USART2_UART_Init()          // UART2 初始化 @1.5Mbps
  │
  ├─ 8. Sim2RealBridge_Init()          // 应用层初始化 ★
  │     ├─ CanFilter_Init() ×2         //   重新初始化 CAN 滤波器
  │     ├─ 注册 12 个电机               //   MWRegisterMotor() ×12
  │     │    每个电机绑定: (busId, nodeId, sender, notifier)
  │     ├─ HAL_CAN_Start() ×2          //   启动 CAN 收发
  │     ├─ BMI088_Init()               //   初始化 IMU
  │     │     ├─ SPI1 重配 @10.5MHz    //     覆盖 CubeMX 的低速配置
  │     │     ├─ 加速度计软复位 + ID 校验
  │     │     ├─ 陀螺仪软复位 + ID 校验
  │     │     ├─ 加速度计: ±3G, 200Hz ODR
  │     │     └─ 陀螺仪: ±1000deg/s, 116Hz BW
  │     ├─ MahonyFilter_Init()         //   初始化姿态滤波器
  │     └─ HAL_UART_Receive_IT()       //   启动 UART2 单字节中断接收
  │
  └─ 9. while(1):                      // 主循环 (~500Hz)
        ├─ Sim2RealBridge_Update()
        └─ HAL_Delay(2)                //   2ms = 500Hz
```

### 7.2 电机启动流程 (上位机发送使能命令)

**上位机必须先发送 ENABLE 命令，电机才能接收 MIT 控制指令。**

```
Step 1: 上位机发送 ENABLE 帧 (0x04)
        例: AA AA 04 00 55 55  (使能 FL 腿 3 个电机)

Step 2: UART2 RX 中断逐字节接收
        → Sim2RealBridge_UartRxHandler()
        → 状态机解析完整帧
        → ProcessUartFrame()

Step 3: 处理 ENABLE 命令 (cmdType = 0x04)
        对 legId 对应的 3 个电机，每个执行:
        
        CAN 帧 1: SET_CONTROLLER_MODE (0x00B)
          → data = TORQUE_CONTROL(1) + MIT_INPUT(9)
          → 设置控制模式为力矩控制 + MIT 输入模式
        
        HAL_Delay(1)  // 等待 1ms
        
        CAN 帧 2: SET_AXIS_STATE (0x007)
          → data = CLOSED_LOOP_CONTROL(0x08)
          → 进入闭环控制状态
        
        HAL_Delay(1)  // 等待 1ms

Step 4: 设置 motorsEnabled = 1 (看门狗激活)

Step 5: 电机反馈闭环状态变化
        → 心跳帧 (0x001): currentState = 0x08 (CLOSED_LOOP_CONTROL)
        → MWReceiver() → MWHeartbeatRec()
```

**时序图**:

```
上位机                  STM32                   CAN1/2              电机 0-5 (CAN1)
  │                       │                       │                    │
  │──AA AA 04 00 55 55──►│                       │                    │
  │                       │──SET_CONTROLLER_MODE─►│──(0x00B)──────────►│
  │                       │  (TORQUE + MIT_INPUT) │                    │
  │                       │       delay 1ms       │                    │
  │                       │──SET_AXIS_STATE──────►│──(0x007, CL=0x08)─►│
  │                       │  (CLOSED_LOOP)        │                    │ 进入闭环
  │                       │       delay 1ms       │◄───HEARTBEAT───────│ state=0x08
  │                       │                       │                    │
  │──AA AA 03 00 [60B]──►│                       │                    │
  │                       │──MIT_CONTROL──────────►│──(0x008)──────────►│
  │                       │──MIT_CONTROL──────────►│──(0x008)──────────►│
  │                       │──MIT_CONTROL──────────►│──(0x008)──────────►│
  │◄────AA AA 83 [144B]──│◄──MIT_FB───────────────│◄──MIT_FB───────────│
  │◄────AA AA 84 [36B]───│  (IMU 数据)            │                    │
```

### 7.3 MIT 控制指令处理流程

```
上位机发送 MIT 帧 (0x03, 66 字节)
  │
  ├─ UART2 中断逐字节接收
  │   └─ 状态机解析，识别 0xAA 0xAA ... 0x55 0x55 完整帧
  │
  ├─ ProcessUartFrame() 验证帧合法性
  │   ├─ 检查帧头帧尾
  │   ├─ 检查 legId ∈ [0, 3]
  │   └─ 检查帧长度 ≥ 66 字节
  │
  ├─ 提取 payload (偏移 4):
  │   for j = 0..2 (3 个电机):
  │     pos    = float32 from frame[offset+0..3]
  │     vel    = float32 from frame[offset+4..7]
  │     kp     = float32 from frame[offset+8..11]
  │     kd     = float32 from frame[offset+12..15]
  │     torque = float32 from frame[offset+16..19]
  │
  ├─ SendMITToMotor(idx, pos, vel, kp, kd, torque)
  │   └─ MWMitControl(busId, nodeId, &mwMit)
  │       ├─ 参数编码: float32 → int16 (见 4.4 节)
  │       ├─ 打包 CAN 8 字节数据帧
  │       └─ sender(busId, canId, data, 8)
  │           ├─ CAN1_Send() → hcan1 (电机 0-5)
  │           └─ CAN2_Send() → hcan2 (电机 6-11)
  │
  └─ 更新看门狗时间戳: lastCmdTick = HAL_GetTick()
```

### 7.4 电机停止流程

**方式 1: 上位机发送 DISABLE 命令**

```
上位机发送: AA AA 05 00 55 55

ProcessUartFrame() 处理:
  → 3 次 CAN 发送: SET_AXIS_STATE + MW_AXIS_STATE_IDLE (0x01)
  → 电机退出闭环，进入空闲
```

**方式 2: 看门狗超时自动阻尼**

```
50ms 内无任何 UART 命令:
  → WatchdogCheck() 触发
  → 向所有 12 个电机发送 MIT 帧:
      pos=0, vel=0, kp=0, kd=2.0, torque=0
  → 纯阻尼模式，电机被动抵抗运动
```

### 7.5 主循环运行时序 (~500Hz)

```
while(1):
  │
  ├─ Sim2RealBridge_Update()               // 执行一次更新
  │   ├─ BMI088_ReadAll()                  //   SPI1 读取 IMU
  │   ├─ MahonyFilter_Update(dt=0.002)     //   姿态融合
  │   ├─ UpdateFeedbackFromSDK()            //   从 SDK 聚合 12 电机数据
  │   │     for i = 0..11:
  │   │       mitFeedback[i]   = motorDataArr[i].motorMIT
  │   │       heartbeatFeedback[i] = motorDataArr[i].heartBeat
  │   ├─ SendMITFeedback()       (149B)    //   UART2 TX
  │   ├─ SendIMUFeedback()       (41B)     //   UART2 TX
  │   ├─ SendEncoderFeedback()   (100B)    //   UART2 TX
  │   ├─ SendHeartbeatFeedback() (89B)     //   UART2 TX
  │   └─ WatchdogCheck()                   //   检查超时
  │
  └─ HAL_Delay(2)                          // 2ms ≈ 500Hz
```

---

## 8. IMU 与姿态估计

### 8.1 BMI088 配置

| 传感器 | 参数 | 配置值 |
|--------|------|--------|
| **加速度计** | 量程 | ±3G |
| | ODR | 200 Hz |
| | 带宽 | ~50Hz (默认) |
| | 灵敏度 | 10920 LSB/g |
| **陀螺仪** | 量程 | ±1000 deg/s |
| | ODR | 1000 Hz |
| | 带宽 | 116 Hz |
| | 灵敏度 | 32.8 LSB/(deg/s) |

### 8.2 SPI1 配置 (运行时重配)

```c
// bmi088.c 中覆盖 CubeMX 生成的 SPI1 配置:
//   CubeMX:  CPOL=High, CPHA=2Edge, Prescaler/256 ≈ 328 KHz  (SPI Mode 3)
//   bmi088:  CPOL=Low,  CPHA=2Edge, Prescaler/8   ≈ 10.5 MHz (SPI Mode 1)
```

### 8.3 Mahony 姿态滤波器

| 参数 | 值 |
|------|-----|
| 算法 | SO(3) 互补滤波器 |
| Kp (比例增益) | 2.0 |
| Ki (积分增益) | 0.01 |
| 更新频率 | 500 Hz (dt = 0.002s) |
| 输出 | Roll, Pitch, Yaw (度) |
| 旋转顺序 | ZYX (Yaw → Pitch → Roll) |

---

## 9. 看门狗与安全机制

### 9.1 软件看门狗

| 参数 | 值 |
|------|-----|
| 超时时间 | 50 ms (WATCHDOG_TIMEOUT_MS) |
| 触发条件 | 50ms 内未收到任何有效 UART 命令 |
| 触发动作 | 所有 12 电机进入**纯阻尼模式** (kp=0, kd=2.0) |
| 生效条件 | motorsEnabled == 1 (至少一次 ENABLE 命令后) |

### 9.2 阻尼模式参数

```c
MW_MIT_CTRL safeMit = {
    .pos    = 0.0f,   // 零位置
    .vel    = 0.0f,   // 零速度
    .kp     = 0.0f,   // 零刚度 (无回复力)
    .kd     = 2.0f,   // 阻尼系数 (抵抗运动)
    .torque = 0.0f    // 零前馈力矩
};
```

### 9.3 安全性说明

- **上电默认**: 电机处于 IDLE (空闲) 状态，不响应任何控制指令
- **使能保护**: 必须由上位机显式发送 ENABLE 命令才能进入闭环
- **通信丢失保护**: 50ms 无指令自动进入阻尼模式，防止电机失控
- **紧急停止**: 上位机可随时发送 DISABLE (0x05) 命令立即停止

---

## 10. 中断与 NVIC 配置

### 10.1 中断优先级

所有中断使用 NVIC Priority Group 4 (抢占优先级 0-15, 无亚优先级):

| 中断源 | IRQn | 抢占优先级 | 用途 |
|--------|------|-----------|------|
| USART2 | USART2_IRQn | 0 | UART2 接收中断 (1 字节) |
| USART1 | USART1_IRQn | 0 | UART1 接收中断 (保留) |
| USART6 | USART6_IRQn | 0 | UART6 接收中断 (保留) |
| CAN1 TX | CAN1_TX_IRQn | 0 | CAN1 发送完成 |
| CAN1 RX0 | CAN1_RX0_IRQn | 0 | CAN1 FIFO0 接收 |
| CAN1 RX1 | CAN1_RX1_IRQn | 0 | CAN1 FIFO1 接收 |
| CAN1 SCE | CAN1_SCE_IRQn | 0 | CAN1 状态变化/错误 |
| CAN2 TX | CAN2_TX_IRQn | 0 | CAN2 发送完成 |
| CAN2 RX0 | CAN2_RX0_IRQn | 0 | CAN2 FIFO0 接收 |
| CAN2 RX1 | CAN2_RX1_IRQn | 0 | CAN2 FIFO1 接收 |
| CAN2 SCE | CAN2_SCE_IRQn | 0 | CAN2 状态变化/错误 |
| SPI1 | SPI1_IRQn | 0 | SPI1 中断 (未使用) |
| TIM10 | TIM1_UP_TIM10_IRQn | 0 | 定时器中断 (未使用) |

### 10.2 CAN 中断回调链

```
CAN1_RX0_IRQHandler()              // 硬件中断
  → HAL_CAN_IRQHandler(&hcan1)     // HAL 层分发
    → HAL_CAN_RxFifo0MsgPendingCallback(&hcan1)  // 用户回调
      → Sim2RealBridge_CAN1RxCallback(&hcan1)
        → CAN_Receive_DataFrame(&hcan1, buf)  // 读取 CAN 帧
        → MWReceiver(1, canId, buf)           // 分发到电机
```

```
CAN2_RX1_IRQHandler()              // 硬件中断
  → HAL_CAN_IRQHandler(&hcan2)     // HAL 层分发
    → HAL_CAN_RxFifo1MsgPendingCallback(&hcan2)  // 用户回调
      → Sim2RealBridge_CAN2RxCallback(&hcan2)
        → CAN_Receive_DataFrame(&hcan2, buf)  // 读取 CAN 帧
        → MWReceiver(2, canId, buf)           // 分发到电机
```

### 10.3 UART2 中断回调链

```
USART2_IRQHandler()                // 硬件中断
  → HAL_UART_IRQHandler(&huart2)   // HAL 层分发
    → HAL_UART_RxCpltCallback(&huart2)  // 用户回调 (接收完成)
      → if (huart->Instance == USART2):
          Sim2RealBridge_UartRxHandler(uartRxByte)  // 状态机解析
          HAL_UART_Receive_IT(&huart2, &uartRxByte, 1)  // 重新使能接收
```

---

## 11. 内存布局

| 存储区 | 容量 | 已使用 | 使用率 |
|--------|------|--------|--------|
| FLASH | 512 KB | 34,036 B | 6.49% |
| RAM | 128 KB | 6,904 B | 5.27% |
| CCMRAM (Core Coupled) | 64 KB | 0 B | 0% |

**关键数据结构内存占用**:

| 数据结构 | 大小 | 数量 | 总占用 |
|---------|------|------|--------|
| `MW_MOTOR_DATA` | ~80 B | 12 | ~960 B |
| `MW_MOTOR_ACCESS_INFO` | ~16 B | 12 | ~192 B |
| `MotorMapEntry` | 5 B | 12 | 60 B |
| `MotorMITFeedback` | 12 B | 12 | 144 B |
| `MotorHeartbeat` | 7 B | 12 | 84 B |
| `MahonyFilter` | 36 B | 1 | 36 B |
| UART RX Buffer | 128 B | 1 | 128 B |
| UART TX Buffer | 200 B | 1 | 200 B |

---

## 12. 源代码文件结构

```
MATTORHORN_CAN1/
├── Core/
│   ├── Inc/                          # CubeMX 生成头文件
│   │   ├── main.h
│   │   ├── can.h                     # CAN 句柄声明
│   │   ├── usart.h                   # UART 句柄声明
│   │   ├── spi.h
│   │   ├── tim.h
│   │   ├── gpio.h
│   │   └── stm32f4xx_it.h
│   ├── Src/                          # CubeMX 生成源文件
│   │   ├── main.c                    # ★ 主入口
│   │   ├── can.c                     # CAN1/2 初始化 (MX_CAN1_Init, MX_CAN2_Init)
│   │   ├── usart.c                   # UART1/2/6 初始化
│   │   ├── spi.c                     # SPI1 初始化
│   │   ├── tim.c                     # TIM10 初始化
│   │   ├── gpio.c
│   │   ├── stm32f4xx_it.c            # ★ 中断服务函数
│   │   └── stm32f4xx_hal_msp.c       # HAL MSP 初始化
│   └── USER/                         # ★ 应用层代码
│       ├── sim2real_bridge.h         # 桥接模块头文件 (协议定义)
│       ├── sim2real_bridge.c         # ★ 核心桥接逻辑 (UART↔CAN)
│       ├── MWMotor.h                 # MW 电机 SDK 头文件 (命令/数据结构)
│       ├── MWMotor.c                 # MW 电机 SDK 实现 (CAN 编解码)
│       ├── CANDrive.h                # CAN 底层驱动头文件
│       ├── CANDrive.c                # CAN 滤波器/发送/接收
│       ├── bmi088.h                  # BMI088 IMU 驱动头文件
│       ├── bmi088.c                  # BMI088 IMU 驱动实现
│       ├── mahony_filter.h           # Mahony 姿态滤波器头文件
│       ├── mahony_filter.c           # Mahony 姿态滤波器实现
│       └── RMLibHead.h              # RM 库头文件 (临界区宏)
├── Drivers/                          # STM32 HAL 库 + CMSIS
├── cmake/                            # CMake 构建配置
├── build/Debug/                      # 构建输出
├── MATTORHORN_CAN1.ioc               # CubeMX 项目文件
├── COMMUICATION_PROTOCOL.md          # ★ 本文档
└── SIM2REAL_TASKLIST.md             # Sim2Real 任务清单
```

---

## 附录 A: 快速参考

### UART2 引脚

```
PD5 → TX (STM32 → 上位机)
PD6 → RX (上位机 → STM32)
Baud: 1,500,000, 8N1
```

### CAN 引脚

```
CAN1: PD0 (RX), PD1 (TX) @ 500Kbps → 电机 0-5
CAN2: PB5 (RX), PB6 (TX) @ 500Kbps → 电机 6-11
```

### 电机地址

```
电机 0-5:  CAN1 nodeId 0-5 (FL: 0,1,2 / FR: 3,4,5)
电机 6-11: CAN2 nodeId 0-5 (RL: 0,1,2 / RR: 3,4,5)
```

### 关键帧速查

| 帧类型 | TYPE | 帧长 | 方向 |
|--------|------|------|------|
| MIT 控制 | 0x03 | 66B | 上位机→STM32 |
| 使能 | 0x04 | 6B | 上位机→STM32 |
| 禁用 | 0x05 | 6B | 上位机→STM32 |
| 清除错误 | 0x06 | 6B | 上位机→STM32 |
| MIT 反馈 | 0x83 | 149B | STM32→上位机 |
| IMU 反馈 | 0x84 | 41B | STM32→上位机 |
| 编码器 | 0x81 | 100B | STM32→上位机 |
| 心跳 | 0x82 | 89B | STM32→上位机 |

---

> **文档版本**: 1.0  
> **最后更新**: 2026-06-23  
> **对应固件**: MATTORHORN_CAN1 (STM32F407IEHx)

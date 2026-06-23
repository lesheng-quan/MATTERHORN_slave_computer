# RC_MATTHORN Sim2Real 任务列表

> 对比参考项目：`~/Lite3_rl_deploy-main`
> 目标：去除 MPC/WBC/Hopf CPG，基于 RL ONNX 策略完成 Jetson Orin 真机部署
> 生成日期：2026-06-21

---

## 0. 两个项目架构对比

### RC_MATTHORN 当前架构（需改造）
```
SBUS串口 → sbus_reader → sbus_parser → MPC → WBC → 串口下发
IMU串口  → imu_reader → state_estimator → ↗
CPG(Hopf) → ↗ (给MPC提供步态)

tools/can_bridge/ (独立C++17程序，不走ROS2):
  SBUS → FSM → ONNX → frame_protocol → 串口下发C板
  D435i IMU → Madgwick → ONNX observation
```

### Lite3_rl_deploy-main 参考架构（目标架构）
```
main.cpp
  └─ StateMachine (state_machine.hpp)
       ├─ ri_ptr_  : RobotInterface      ← SerialRobotInterface (UART2↔STM32)
       ├─ uc_ptr_  : UserCommandInterface ← SbusSerialInterface (UART1↔SBUS)
       ├─ cp_ptr_  : ControlParameters   (无需改动)
       └─ 状态机各状态（Idle/StandUp/RLControl/JointDamping）← 无需改动
```

### 核心差异总结

| 维度 | RC_MATTHORN | Lite3_rl_deploy-main |
|------|-------------|---------------------|
| 控制范式 | MPC+WBC+CPG (传统控制) | RL ONNX 策略 (强化学习) |
| 通信协议(下行) | `AA 55 \| LEN \| TYPE \| SEQ \| PAYLOAD \| CRC16 \| 0D 0A` | `AA AA \| type \| legId \| payload \| 55 55` |
| 通信协议(上行) | 未实现(ZeroSensorSource) | `AA AA \| type \| payload \| 55 55` (0x81/0x82/0x83/0x84) |
| SBUS归一化 | 1000~2000, 中心1500 | 172~1811, 中心992 |
| 速度量程 | vx=1.5, vy=1.0, wz=2.5 | vx=0.8, vy=0.8, wz=0.8 |
| Observation(45维) | [vel(12), pos(12), IMU(9), action(12)] | [omega(3), grav(3), cmd(3), pos(12), vel(12), action(12)] |
| IMU来源 | D435i (librealsense2+Madgwick) | STM32 BMI088 (UART 0x84帧) |

---

## 1. 阶段一：代码架构重构 — 去除 MPC/WBC/CPG，引入 RL 策略

### 任务 1.1：去除 MPC/WBC/Hopf CPG 相关代码与依赖

**需删除的文件/目录：**

| 路径 | 说明 |
|------|------|
| `src/sbus_stack/src/mpc_node.cpp` | MPC 节点 |
| `src/sbus_stack/src/wbc_node.cpp` | WBC 节点 |
| `src/sbus_stack/src/cpg_node.cpp` | Hopf CPG 步态节点 |
| `third_party/convexMPC/` | 稀疏凸 MPC 求解器 |
| `third_party/WBC/` + `third_party/WBC_Ctrl/` | WBC 全身控制库 |
| `third_party/JCQP/` | QP 求解器 |
| `third_party/osqp/` | OSQP 求解器 |
| `third_party/qpOASES/` | qpOASES 求解器 |
| `third_party/SparseCMPC/` | 稀疏 MPC 求解器 |
| `src/sbus_stack/msg/MpcOutput.msg` | MPC 输出消息 |
| `src/sbus_stack/msg/MpcCommand.msg` | MPC 命令消息 |
| `src/sbus_stack/msg/CpgState.msg` | CPG 状态消息 |

**需修改的文件：**
- `src/sbus_stack/CMakeLists.txt`：移除 mpc_node/wbc_node/cpg_node 编译目标，移除第三方依赖
- `src/sbus_stack/launch/bringup.launch.py`：移除 MPC/WBC/CPG 节点启动
- `src/sbus_stack/src/sbus_parser_node.cpp`：移除 `/mpc/command` 发布（改为直接输出速度命令）

### 任务 1.2：迁移到 Lite3 式状态机架构

**方案：** 将 `can_bridge` 的模块融入 Lite3 的状态机框架，复用：
- `state_machine/` (Idle → StandUp → RL → JointDamping)
- `run_policy/` (PolicyRunnerBase → Lite3TestPolicyRunnerONNX)
- `interface/robot/robot_interface.h` (RobotInterface 抽象)
- `interface/user_command/user_command_interface.h` (UserCommandInterface 抽象)
- `interface/robot/serial/serial_robot_interface.hpp` (STM32 串口通信)
- `interface/user_command/serial/sbus_serial_interface.hpp` (SBUS 遥控器)

**具体步骤：**
1. 将 `can_bridge` 中的 `onnx_policy.hpp/.cpp` 功能合并到 `run_policy/lite3_test_policy_runner_onnx.cpp`
2. 将 `can_bridge` 中的 `realsense_imu_source.hpp` + `madgwick_filter.hpp` 合并到 `interface/robot/serial/imu_source.hpp` 的 `IMU_SOURCE=2` 分支
3. 将 `can_bridge` 中的 `frame_protocol.hpp` 替换为 `serial_robot_interface.hpp` 的协议（或根据 STM32 固件选择）
4. 修改 `state_machine.hpp` 的 `USE_CUSTOM_HW` 分支挂接自定义硬件

### 任务 1.3：统一 Observation 构造（⚠️ 最关键）

**RC_MATTHORN `onnx_policy.hpp` 的 45 维：**
```
[0..11]   joint_vel[12]       (rad/s)
[12..23]  joint_pos[12]       (rad)
[24..32]  IMU [rpy(3), omega(3), acc(3)]
[33..44]  last_actions[12]    (rad)
```

**Lite3 `lite3_test_policy_runner_onnx.hpp` 的 45 维：**
```
[0..2]    base_omega(3) × omega_scale(0.25)
[3..5]    projected_gravity(3)  ← R^{-1} × [0,0,-1]
[6..8]    cmd_vel(3) × max_cmd_vel(0.8, 0.8, 0.8)
[9..20]   (joint_pos - default_pos)(12)
[21..32]  joint_vel(12) × dof_vel_scale(0.05)
[33..44]  last_action(12)
```

**⚠️ 顺序、归一化、特征工程完全不同！** 必须确认：
- 你的训练代码用的哪种 observation 顺序
- 是否需要 `projected_gravity`（旋转矩阵逆×重力方向）
- 速度命令是否作为 observation 输入
- 缩放因子（omega_scale, dof_vel_scale, action_scale）是否与训练一致

---

## 2. 阶段二：STM32 串口通信测试

### 任务 2.1：验证 STM32 串口基本连通性

**测试步骤：**
```bash
# 1. 确认串口设备存在
ls -la /dev/ttyTHS2    # Jetson UART2
ls -la /dev/ttyUSB1    # USB转串口(开发阶段)

# 2. 串口权限
sudo usermod -aG dialout $USER && newgrp dialout

# 3. 手动连通测试
minicom -D /dev/ttyTHS2 -b 1500000
# 或
picocom /dev/ttyTHS2 -b 1500000
```

**验证项：**
- [ ] 串口设备可打开，无权限错误
- [ ] STM32 上电后串口有数据输出
- [ ] 波特率匹配（1.5Mbps 或 115200，取决于 STM32 固件配置）
- [ ] 电平匹配：Jetson UART 3.3V TTL，不能直连 RS232/RS485

### 任务 2.2：验证下行帧协议一致性（🔴 P0 阻塞项）

**两个项目的协议不同：**

| | RC_MATTHORN `frame_protocol.hpp` | Lite3 `serial_robot_interface.hpp` |
|---|---|---|
| 帧头 | `0xAA 0x55` | `0xAA 0xAA` |
| 帧尾 | `0x0D 0x0A` | `0x55 0x55` |
| 结构 | LEN+TYPE+SEQ+PAYLOAD+CRC16 | TYPE+legId+PAYLOAD |
| 校验 | CRC16-CCITT | 无 |
| 指令 | ctrl_mode+fsm_state+q_des[12]+timestamp | MIT: legId+3×(pos,vel,kp,kd,torque) |

**必须确认你的 STM32 固件用的是哪一种协议，然后统一。**

**回环测试方法：**
1. PC 发一帧 → STM32 原样回显 → PC 解析校验
2. 逐步增加帧率，验证无丢帧
3. 检查 SEQ 连续性

### 任务 2.3：验证上行状态帧解析

**Lite3 上行帧类型：**
| 类型 | 内容 | 字节数 | 单位 |
|------|------|--------|------|
| `0x81` 编码器 | 12×(pos+vel) | ~100 | turns? |
| `0x82` 心跳 | 12×(error+state+flags+life) | 89 | - |
| `0x83` MIT | 12×(pos+vel+torque) | 149 | rad, rad/s, Nm |
| `0x84` IMU | rpy[3]+gyro[3]+acc[3] | 41 | deg, deg/s, m/s² |

**验证项：**
- [ ] `0x83` MIT 反馈：pos/vel/torque 数值合理（静止时 pos≈默认角度，vel≈0）
- [ ] `0x84` IMU 反馈：静止时 rpy≈[0,0,0]，acc≈[0,0,9.81]
- [ ] 帧头帧尾正确，无解析错误
- [ ] tick 持续递增（`GetInterfaceTimeStamp()` 正常推进）

### 任务 2.4：端到端延迟测量

**测量方法：**
1. 在指令帧中嵌入 `timestamp_ms`
2. STM32 收到后回显该时间戳
3. Jetson 侧计算收发时间差

**目标：** <10ms 端到端延迟（Jetson发指令 → STM32 → CAN → 电机 → 编码器 → STM32 → Jetson收到）

---

## 3. 阶段三：D435i IMU 数据传输给 ONNX

### 任务 3.1：选择 IMU 数据源

| IMU_SOURCE | 来源 | 优点 | 缺点 |
|:---:|---|---|---|
| **1 (推荐)** | STM32 BMI088 | 延迟最低，链路最简，无额外硬件 | 需 STM32 固件支持 0x84 帧 |
| 2 | D435i librealsense2 | 已有 RC_MATTHORN 实现 | 需 USB3，延迟高，关节状态仍需 STM32 |
| 3 | Jetson 板载 IMU | 无额外线缆 | 未实现(stub) |

### 任务 3.2：D435i IMU 需传输给 ONNX 的参数（IMU_SOURCE=2 时）

**RC_MATTHORN `realsense_imu_source.hpp` 已实现，需传输：**

| 参数 | 类型 | 单位 | D435i 原始输出 | ONNX 中的用途 |
|---|---|---|---|---|
| `imu_rpy[3]` | float[3] | rad | 无(需Madgwick融合) | projected_gravity 或直接 RPY |
| `imu_omega[3]` | float[3] | rad/s | gyro直接输出(rad/s) | base_omega × omega_scale |
| `imu_acc[3]` | float[3] | m/s² | accel直接输出(m/s²) | 可选，部分策略不用 |

**关键注意点：**

1. **RPY 不是 D435i 直接输出**：需要 Madgwick/Mahony 滤波器从 gyro+accel 融合
   - RC_MATTHORN 已实现 `madgwick_filter.hpp`
   - 参数：`beta=0.1`（越大越信任加速度计）
   - 采样率：gyro=200Hz, accel=250Hz

2. **projected_gravity 计算**：Lite3 策略不用直接 RPY，而是：
   ```cpp
   projected_gravity = R^{-1} × [0, 0, -1]  // 旋转矩阵逆 × 重力方向
   ```
   需要从 RPY 构建旋转矩阵再计算

3. **坐标系对齐**：D435i IMU 坐标系与机器人 body 系可能不同
   - D435i: X右, Y下, Z前（Intel惯例）
   - 机器人: X前, Y左, Z上（机器人惯例）
   - **需要旋转矩阵转换**

4. **关节状态缺失**：D435i 只提供 IMU，关节 pos/vel/torque **必须从 STM32 上行帧获取**

5. **单位转换对比**：

| 数据 | STM32 BMI088 (IMU_SOURCE=1) | D435i (IMU_SOURCE=2) |
|---|---|---|
| RPY | 度 → 需×π/180 转弧度 | Madgwick输出弧度 → 无需转换 |
| Gyro | 度/秒 → 需×π/180 转弧度/秒 | rad/s → 无需转换 |
| Accel | m/s² → 无需转换 | m/s² → 无需转换 |

### 任务 3.3：D435i IMU 采集参数调优

```cpp
// realsense_imu_source.hpp 关键参数
gyro_fps = 200;      // 陀螺仪采样率（D435i支持: 200, 400）
accel_fps = 250;     // 加速度计采样率（D435i支持: 250, 500）
madgwick_beta = 0.1; // 滤波器步长
```

**调优建议：**
- RL 策略以 ~50Hz 采样 IMU，200Hz 绰绰有余
- beta=0.1：对加速度噪声较鲁棒，但响应稍慢
- beta=0.3：响应快，但对振动敏感（四足行走时振动大）
- **建议从 0.1 开始，实测调整**

---

## 4. 阶段四：遥控器解算数据映射验证

### 任务 4.1：SBUS 通道 → 速度/角速度映射对比（🟡 P1）

| 参数 | RC_MATTHORN can_bridge | Lite3 keyboard | Lite3 SBUS |
|---|---|---|---|
| 前后 vx | ch3→normalize→×1.5 | 'w/s'→±0.1步进→×0.8 | ch3→normalize→×0.8 |
| 左右 vy | ch4→normalize→×1.0 | 'a/d'→±0.1步进→×0.8 | -ch4→normalize→×0.8 |
| 转向 wz | ch1→normalize→×2.5 | 'q/e'→±0.1步进→×0.8 | -ch1→normalize→×0.8 |

**关键差异：**

1. **SBUS 归一化范围不同**：
   - RC_MATTHORN: 原始值 1000~2000, 中心 1500
   - Lite3: 原始值 172~1811, 中心 992
   - ⚠️ **标准 SBUS 协议范围是 172~1811**，RC_MATTHORN 的 1000~2000 可能是特定遥控器

2. **最大速度不同**：
   - RC_MATTHORN: `max_cmd_vel = (1.5, 1.0, 2.5)`
   - Lite3: `max_cmd_vel = (0.8, 0.8, 0.8)`
   - **必须与训练时的命令速度范围一致！**

3. **方向反转**：
   - Lite3 SBUS: `side = -ch4`, `turn = -ch1`（有负号）
   - RC_MATTHORN: 无反转
   - 需要根据实际遥控器摇杆方向确认

4. **死区**：
   - RC_MATTHORN: 归一化后 ±0.05
   - Lite3: 原始值 ±20

### 任务 4.2：验证遥控器映射合理性

**测试步骤：**
1. 连接 SBUS 接收机，打印 16 通道原始值
2. 推摇杆，确认通道值变化方向与预期一致
3. 确认归一化后范围在 [-1, 1]
4. 对比键盘模式下 `forward_vel_scale=0.5` 时机器人的行为
5. **统一 max_cmd_vel**：训练时用的命令速度范围必须与真机映射一致

### 任务 4.3：模式切换逻辑验证

| 切换 | RC_MATTHORN FSM | Lite3 keyboard | Lite3 SBUS |
|---|---|---|---|
| 进入 Stand | ch7=2000 | 'z' 键 | sw1 上升沿(ch5>1400) |
| 进入 RL | ch6 上升沿(1000→2000) | 'c' 键 | sw2 上升沿(ch6>1400) |
| 急停 | failsafe→PASSIVE | 'r' 键 | ch7+ch8 同时>1400 |
| 恢复 | ch6 重新上膛 | - | sw1/sw2 重新触发 |

**验证项：**
- [ ] 遥控器拨杆映射与代码逻辑匹配
- [ ] 急停优先级最高
- [ ] failsafe 时自动进入安全态
- [ ] 速度衰减：300ms 无新帧 → 速度归零

---

## 5. 阶段五：CAN 数据传递 — 电机指令下发与状态回读

### 任务 5.1：确认 MIT 模式指令格式

**Lite3 `SerialRobotInterface::SendMitCommand()` 下发格式：**
```
每腿一帧: AA AA | 0x03 | legId | 3×(pos vel kp kd torque)float32 | 55 55 = 62 字节
4 腿 × 62 = 248 字节/控制周期
```

**力矩公式：** `τ = kp×(qDes - q) + kd×(vDes - v) + tau_ff`

**PD 增益（Lite3 默认）：**
- RL 模式: kp=30, kd=1
- StandUp 模式: kp=100, kd=2.5

**验证项：**
- [ ] STM32 固件支持 0x03 MIT 命令格式
- [ ] 电机编号映射: FL(0,1,2) FR(3,4,5) HL(6,7,8) HR(9,10,11)
- [ ] 小端字节序（x86 和 STM32 均为小端）

### 任务 5.2：确认电机使能/失能命令

| 命令 | 类型码 | 帧格式 | 用途 |
|------|--------|--------|------|
| ENABLE | 0x04 | `AA AA \| 0x04 \| legId \| 55 55` | 电机进入闭环 |
| DISABLE | 0x05 | `AA AA \| 0x05 \| legId \| 55 55` | 电机退出闭环 |
| CLEAR_ERROR | 0x06 | `AA AA \| 0x06 \| legId \| 55 55` | 清除电机错误 |

**上电顺序：**
```
1. DISABLE 所有电机
2. CLEAR_ERROR 所有电机
3. ENABLE 所有电机
4. 等待 100ms
5. 进入 Idle → StandUp → RL
```

### 任务 5.3：电机反馈数据验证（🔴 P0）

**MIT 反馈 0x83：** pos(rad), vel(rad/s), torque(Nm)

**关节方向与顺序验证：**
1. 只给 1 个电机上电
2. 给小 qDes 偏移（±0.1 rad）
3. 观察电机转向是否与预期一致
4. 依次测试 12 个关节

**关节默认角度（Lite3）：**
```cpp
dof_pos_default << 0.0, -0.65, 1.30,   // FL: HipX, HipY, Knee
                   0.0, -0.65, 1.30,   // FR
                   0.0, -0.65, 1.30,   // HL
                   0.0, -0.65, 1.30;   // HR
```

**action_scale（Lite3）：**
```cpp
action_scale = {0.125, 0.25, 0.25,   // FL
                0.125, 0.25, 0.25,   // FR
                0.125, 0.25, 0.25,   // HL
                0.125, 0.25, 0.25};  // HR
```

**⚠️ 你的机器人关节方向/顺序可能不同，必须实测确认！**

### 任务 5.4：CAN 总线带宽验证

**带宽核算（1.5Mbps，500Hz 反馈）：**

| 方向 | 每周期字节 | 频率 | 带宽 |
|------|-----------|------|------|
| STM32→Jetson (MIT 0x83) | 149 | 500Hz | 596 kbps |
| STM32→Jetson (IMU 0x84) | 41 | 500Hz | 164 kbps |
| Jetson→STM32 (MIT×4腿) | 248 | 500Hz | 992 kbps |
| **合计** | | | **~1.75 Mbps** |

**1.5Mbps 不够！** 推荐方案：
- **方案A（推荐）**：升波特率到 3Mbps，全帧 500Hz 无压力
- **方案B**：保持 1.5Mbps，降反馈到 200Hz，命令仍 500Hz
- **方案C**：只发 MIT+IMU（跳过编码器和心跳），1.5Mbps 勉强

**验证方法：** 持续运行 5 分钟，统计 SEQ 跳变率应 <0.1%

### 任务 5.5：安全机制验证

| 安全机制 | 实现位置 | 验证方法 |
|---------|---------|---------|
| 看门狗 | STM32 固件 | 拔掉 Jetson 串口，5ms 内电机进入阻尼 |
| 姿态保护 | `rl_control_state_onnx.hpp:126` | 手动倾斜机器人 >30°，应自动切 JointDamping |
| 关节限位 | `control_parameters.h` | 超限指令应被截断 |
| 力矩饱和 | STM32 固件 | 超限力矩应被截断（40/40/65 Nm） |
| 软停 | 遥控器 `soft_stop_flag` | ch7+ch8 同时拨上 → JointDamping |
| 传感器检查 | `idle_state.hpp` | IMU/joint 数据异常时阻止 StandUp |

---

## 6. 阶段六：Jetson Orin 部署

### 任务 6.1：Jetson Orin 系统环境配置

```bash
# 1. 系统更新与基础工具
sudo apt update && sudo apt install -y \
  build-essential cmake git libdw-dev python3-pip

# 2. 向后兼容的堆栈回溯
sudo wget https://raw.githubusercontent.com/bombela/backward-cpp/master/backward.hpp \
  -O /usr/include/backward.hpp

# 3. 锁频与最大功耗模式
sudo jetson_clocks              # 锁定 CPU/GPU 最高频率
sudo nvpmodel -m 0              # MAXN 功耗模式（15W）

# 4. 串口权限
sudo usermod -aG dialout $USER
newgrp dialout

# 5. 串口设备别名（防止 USB 口顺序变化）
# 创建 /etc/udev/rules.d/99-serial.rules
# KERNELS=="1-1.1", MODE="0666", SYMLINK+="lite3_lcb"    # ttyTHS2
# KERNELS=="1-1.2", MODE="0666", SYMLINK+="sbus_rx"      # ttyTHS1

# 6. 关闭无关服务（节省 CPU）
sudo systemctl stop nvargus-daemon   # ISP 相机守护进程
sudo systemctl stop docker           # Docker 守护进程
```

### 任务 6.2：ONNX Runtime aarch64 配置

```bash
# 验证 onnxruntime 为 aarch64 版
file third_party/onnxruntime/arm/lib/libonnxruntime.so
# 应输出: ELF 64-bit LSB shared object, ARM aarch64

# 如果没有 arm 版，需要下载：
# https://github.com/microsoft/onnxruntime/releases
# 选择 onnxruntime-linux-aarch64-1.22.0.tgz
```

**Lite3 项目已自带 `third_party/onnxruntime/arm/`，可直接复用。**

### 任务 6.3：librealsense2 编译安装（仅 IMU_SOURCE=2 时需要）

```bash
# Jetson 上从源码编译 librealsense2（约 20 分钟）
git clone https://github.com/IntelRealSense/librealsense2.git
cd librealsense2 && mkdir build && cd build
cmake .. -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
         -DFORCE_RSUSB_BACKEND=ON  # Jetson 需要 USB 后端
make -j$(nproc) && sudo make install
sudo ldconfig

# 验证
realsense-info  # 应检测到 D435i
```

### 任务 6.4：Eigen 库

Lite3 自带 `third_party/eigen/`，无需额外安装。

### 任务 6.5：编译部署（🟡 P1）

**方案 A（推荐）：在 Jetson Orin 上原生编译**
```bash
cd /path/to/Lite3_rl_deploy-main
mkdir build && cd build
cmake .. -DBUILD_PLATFORM=arm -DBUILD_SIM=OFF -DSEND_REMOTE=OFF \
         -DUSE_CUSTOM_HW=ON -DIMU_SOURCE=1
make -j
```

**方案 B：交叉编译（x86 主机上用 aarch64 工具链）**
```bash
# 安装交叉工具链
sudo apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu

# 编译
mkdir build && cd build
cmake .. -DBUILD_PLATFORM=arm -DBUILD_SIM=OFF -DUSE_CUSTOM_HW=ON -DIMU_SOURCE=1 \
         -DCMAKE_C_COMPILER=aarch64-linux-gnu-gcc \
         -DCMAKE_CXX_COMPILER=aarch64-linux-gnu-g++
make -j
```

**编译选项说明：**
| 选项 | 值 | 说明 |
|------|---|------|
| `BUILD_PLATFORM` | `arm` | aarch64 平台 |
| `BUILD_SIM` | `OFF` | 不使用仿真器 |
| `USE_CUSTOM_HW` | `ON` | 使用自定义串口硬件（STM32+SBUS） |
| `IMU_SOURCE` | `1`/`2`/`3` | IMU 来源选择 |

### 任务 6.6：实时性优化

```bash
# 1. 给关键线程设实时优先级（需 root 或 ulimit -r）
# 在代码中: pthread_setschedparam(..., SCHED_FIFO, {99})

# 2. CPU 隔离（可选，修改 /boot/extlinux.conf）
# isolcpus=4,5  # 隔离 2 个大核给控制线程

# 3. PREEMPT_RT 内核（可选，NVIDIA L4T 有预编译补丁）
# 下载对应 L4T 版本的 RT 补丁，替换内核

# 4. ONNX 单线程（已配置）
# session_options_.SetIntraOpNumThreads(1);
```

### 任务 6.7：部署上电流程

```
1. 下位机 STM32 上电 → 进入阻尼模式（kd=2, kp=0, tau=0）
2. Jetson 启动 rl_deploy
3. Idle 态确认传感器正常：
   ✓ JointDataNormalCheck()：12 关节 pos/vel 在合理范围
   ✓ ImuDataNormalCheck()：RPY 接近水平，accel 在 0.1~3.0g
4. 遥控器拨杆 → StandUp → 站立稳定（等待 2~3 秒）
5. 遥控器拨杆 → RL Control → 策略接管
6. 急停/倾倒 → JointDamping → 自动回 Idle（3 秒后）
```

---

## 7. 阶段七：系统集成测试

### 任务 7.1：桌面联调（回环测试，不接电机）

**条件：** STM32 不接电机，只接编码器供电

**验证项：**
- [ ] UART2 收到 STM32 状态帧（0x83 + 0x84）
- [ ] SBUS 通道正确解码（推摇杆，观察打印值）
- [ ] ONNX 推理正常（输入非零，输出非零）
- [ ] 下行指令帧 STM32 正确解析（STM32 回显 SEQ+CRC）
- [ ] tick 持续推进，状态机正常切换
- [ ] 遥控器模式切换：Idle → StandUp → RL → Damping

### 任务 7.2：单关节手动测试

1. 只给 1 个电机上电
2. 给小 qDes（±0.1 rad）
3. 确认转向正确，编码器反馈正确
4. 依次测试 12 个关节
5. 确认 `robot2policy_idx` 映射正确

### 任务 7.3：站立测试

1. 12 电机上电，StandUp 状态
2. 用 StandUp 的默认 kp=100/kd=2.5 试站立
3. 确认机器人能稳定站立 30 秒以上
4. 观察关节位置是否保持默认站立角度

### 任务 7.4：RL 策略测试

1. 切换到 RL 模式，kp=30/kd=1
2. 遥控器给出小速度指令
3. 确认步态稳定，无异响
4. 逐步增大速度，测试策略鲁棒性
5. 测试急停：松开摇杆 → 机器人应减速停下
6. 测试姿态保护：手动倾斜 → 应自动切 JointDamping

---

## 8. 风险与优先级总结

| 优先级 | 任务编号 | 任务 | 风险 | 阻塞因素 |
|:---:|:---:|---|---|---|
| 🔴 P0 | 2.2 | 帧协议一致性 | 两项目协议不同 | STM32 固件版本 |
| 🔴 P0 | 1.3 | Observation 构造 | 顺序/归一化不一致导致策略输出错误 | 训练代码确认 |
| 🔴 P0 | 5.3 | 关节方向与顺序 | 接反导致失控 | 实测确认 |
| 🟡 P1 | 4.1 | 遥控器速度映射 | max_cmd_vel 不一致导致行为偏差 | 参数调优 |
| 🟡 P1 | 3.1 | IMU 数据源选择 | D435i vs STM32，影响链路复杂度 | 硬件决定 |
| 🟡 P1 | 6.5 | 编译部署 | aarch64 onnxruntime 是否可用 | 环境配置 |
| 🟢 P2 | 6.6 | 实时性优化 | 延迟抖动可能导致策略发散 | 性能调优 |
| 🟢 P2 | 5.4 | CAN 带宽验证 | 长时间运行可能丢包 | 压测验证 |
| 🟢 P2 | 3.3 | Madgwick 参数调优 | beta 值影响姿态估计精度 | 实测调整 |

---

## 9. 推荐执行顺序

```
阶段1 (代码重构) ──────────────────────────────────────
  1.1 去除MPC/WBC/CPG → 1.2 迁移到Lite3架构 → 1.3 统一Observation

阶段2 (STM32通信) ──────────────────────────────────────
  2.1 串口连通 → 2.2 协议一致性 → 2.3 上行帧解析 → 2.4 延迟测量

阶段3 (IMU) ────────────────────────────────────────────
  3.1 选择IMU源 → 3.2 D435i参数(如选) → 3.3 参数调优(如选)

阶段4 (遥控器) ─────────────────────────────────────────
  4.1 映射对比 → 4.2 合理性验证 → 4.3 模式切换验证

阶段5 (CAN电机) ────────────────────────────────────────
  5.1 MIT指令格式 → 5.2 使能/失能 → 5.3 反馈验证 → 5.4 带宽 → 5.5 安全

阶段6 (Jetson部署) ─────────────────────────────────────
  6.1 系统环境 → 6.2 ONNX Runtime → 6.3 librealsense2(如需) → 6.4 Eigen
  → 6.5 编译 → 6.6 实时性 → 6.7 上电流程

阶段7 (集成测试) ──────────────────────────────────────
  7.1 桌面联调 → 7.2 单关节 → 7.3 站立 → 7.4 RL策略
```

**预计总工时：** 2~3 周（含调试和反复验证）

# Motor Control Serial Communication Library

基于Linux USB串口的电机控制通信库，支持12个电机的速度、力矩、位置和MIT模式控制。

## 目录结构

```
uart_rdk/
├── uart_protocol.h      # 协议定义
├── serial_port.h        # 串口类头文件
├── serial_port.cpp      # 串口类实现
├── motor_controller.h   # 电机控制器头文件
├── motor_controller.cpp # 电机控制器实现
├── main.cpp             # 主程序
└── CMakeLists.txt       # 构建配置
```

## 编译

```bash
mkdir build && cd build
cmake ..
make
```

## 使用方法

### 命令行模式

```bash
# 速度控制 (turns/s)
./motor_control /dev/ttyUSB0 speed 1 10.0

# 力矩控制 (Nm)
./motor_control /dev/ttyUSB0 torque 2 0.5

# 位置控制 (turns)
./motor_control /dev/ttyUSB0 position 3 5.0

# MIT模式控制
./motor_control /dev/ttyUSB0 mit 4 0 0 10 0.5 0

# 设置电机名称
./motor_control /dev/ttyUSB0 name 1 Motor_1

# 运行测试序列
./motor_control /dev/ttyUSB0 test
```

### 交互模式

```bash
./motor_control /dev/ttyUSB0
# 或
./motor_control /dev/ttyUSB0 interactive
```

## 协议格式

| 帧头(2B) | 命令(1B) | 电机ID(1B) | 数据(NB) | 帧尾(2B) |
|----------|----------|------------|----------|----------|
| AA AA    | XX       | 01-0C      | ...      | 55 55    |

### 命令类型

| 命令 | 代码 | 数据格式 |
|------|------|----------|
| 设置名称 | 0x01 | 字符串 |
| 速度控制 | 0x02 | float (4B) |
| 力矩控制 | 0x03 | float (4B) |
| 位置控制 | 0x04 | float + int16 + int16 |
| MIT模式 | 0x05 | 5 x float |

## API使用示例

```cpp
#include "motor_controller.h"

int main() {
    motor::MotorController controller("/dev/ttyUSB0");

    // 速度控制
    controller.setSpeed(1, 10.0f);

    // 力矩控制
    controller.setTorque(2, 0.5f);

    // 位置控制
    controller.setPosition(3, 5.0f);

    // MIT模式
    controller.setMitMode(4, 0.0f, 0.0f, 10.0f, 0.5f, 0.0f);

    return 0;
}
```

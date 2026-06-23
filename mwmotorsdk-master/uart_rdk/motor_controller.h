/**
 * @file motor_controller.h
 * @brief 电机控制器类
 */

#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "serial_port.h"
#include "uart_protocol.h"
#include <memory>
#include <functional>

namespace motor {

/**
 * @brief 电机状态
 */
struct MotorState {
    uint8_t id;
    std::string name;
    bool is_active;
    float last_position;
    float last_velocity;
    float last_torque;
};

/**
 * @brief 电机控制器类
 *
 * 封装串口通信和协议，提供简洁的电机控制接口
 */
class MotorController {
public:
    using ResponseCallback = std::function<void(const std::vector<uint8_t>&)>;

    /**
     * @brief 默认构造函数
     */
    MotorController() = default;

    /**
     * @brief 构造并连接串口
     * @param device 串口设备路径
     * @param config 串口配置
     */
    MotorController(const std::string& device, const SerialConfig& config = SerialConfig());

    /**
     * @brief 析构函数
     */
    ~MotorController() = default;

    // 禁止拷贝
    MotorController(const MotorController&) = delete;
    MotorController& operator=(const MotorController&) = delete;

    // 允许移动
    MotorController(MotorController&&) = default;
    MotorController& operator=(MotorController&&) = default;

    /**
     * @brief 连接串口
     * @param device 串口设备路径
     * @param config 串口配置
     */
    void connect(const std::string& device, const SerialConfig& config = SerialConfig());

    /**
     * @brief 断开连接
     */
    void disconnect();

    /**
     * @brief 检查是否已连接
     */
    bool isConnected() const;

    /**
     * @brief 获取串口对象
     */
    SerialPort& getSerialPort() { return *serial_port_; }
    const SerialPort& getSerialPort() const { return *serial_port_; }

    // ==================== 电机控制接口 ====================

    /**
     * @brief 设置电机名称
     * @param motor_id 电机ID (1-12)
     * @param name 名称字符串
     * @return 发送的字节数
     */
    ssize_t setMotorName(uint8_t motor_id, const std::string& name);

    /**
     * @brief 速度控制
     * @param motor_id 电机ID (1-12)
     * @param speed 速度值 (turns/s)
     * @return 发送的字节数
     */
    ssize_t setSpeed(uint8_t motor_id, float speed);

    /**
     * @brief 力矩控制
     * @param motor_id 电机ID (1-12)
     * @param torque 力矩值 (Nm)
     * @return 发送的字节数
     */
    ssize_t setTorque(uint8_t motor_id, float torque);

    /**
     * @brief 位置控制
     * @param motor_id 电机ID (1-12)
     * @param position 位置值 (turns)
     * @param vel_ff 速度前馈 (0.001 turns/s)
     * @param torque_ff 力矩前馈 (0.001 Nm)
     * @return 发送的字节数
     */
    ssize_t setPosition(uint8_t motor_id, float position,
                        int16_t vel_ff = 0, int16_t torque_ff = 0);

    /**
     * @brief MIT模式控制
     * @param motor_id 电机ID (1-12)
     * @param position 位置值 (turns)
     * @param velocity 速度前馈 (turns/s)
     * @param kp 比例增益 (0-500)
     * @param kd 微分增益 (0-5)
     * @param torque 力矩前馈 (Nm)
     * @return 发送的字节数
     */
    ssize_t setMitMode(uint8_t motor_id, float position,
                       float velocity, float kp, float kd, float torque);

    /**
     * @brief 发送原始帧数据
     * @param frame 帧数据
     * @return 发送的字节数
     */
    ssize_t sendRawFrame(const std::vector<uint8_t>& frame);

    /**
     * @brief 读取响应数据
     * @param max_size 最大读取字节数
     * @return 读取的数据
     */
    std::vector<uint8_t> readResponse(size_t max_size = 256);

    /**
     * @brief 设置响应回调函数
     * @param callback 回调函数
     */
    void setResponseCallback(ResponseCallback callback) {
        response_callback_ = std::move(callback);
    }

    /**
     * @brief 获取电机状态
     * @param motor_id 电机ID
     * @return 电机状态
     */
    const MotorState& getMotorState(uint8_t motor_id) const;

    /**
     * @brief 获取所有电机状态
     * @return 电机状态列表
     */
    const std::vector<MotorState>& getAllMotorStates() const { return motor_states_; }

private:
    std::unique_ptr<SerialPort> serial_port_;
    std::vector<MotorState> motor_states_;
    ResponseCallback response_callback_;

    void initializeMotorStates();
};

} // namespace motor

#endif // MOTOR_CONTROLLER_H

/**
 * @file uart_protocol.h
 * @brief 电机控制串口通信协议定义
 *
 * 协议格式: | 帧头(2字节) | 命令类型(1字节) | 电机ID(1字节) | 数据(N字节) | 帧尾(2字节) |
 */

#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <cstdint>
#include <vector>
#include <cstring>

namespace motor {

// 帧头和帧尾定义
constexpr uint8_t FRAME_HEADER_1 = 0xAA;
constexpr uint8_t FRAME_HEADER_2 = 0xAA;
constexpr uint8_t FRAME_TAIL_1 = 0x55;
constexpr uint8_t FRAME_TAIL_2 = 0x55;

// 命令类型定义
enum class CommandType : uint8_t {
    SET_NAME     = 0x01,  // 设置电机名称
    SPEED        = 0x02,  // 速度控制
    TORQUE       = 0x03,  // 力矩控制
    POSITION     = 0x04,  // 位置控制
    MIT_MODE     = 0x05   // MIT控制模式
};

// 电机ID范围
constexpr uint8_t MIN_MOTOR_ID = 1;
constexpr uint8_t MAX_MOTOR_ID = 12;

// MIT模式参数范围
constexpr float MIT_KP_MIN = 0.0f;
constexpr float MIT_KP_MAX = 500.0f;
constexpr float MIT_KD_MIN = 0.0f;
constexpr float MIT_KD_MAX = 5.0f;

/**
 * @brief 协议帧结构
 */
struct ProtocolFrame {
    uint8_t header1;
    uint8_t header2;
    uint8_t command;
    uint8_t motor_id;
    std::vector<uint8_t> data;
    uint8_t tail1;
    uint8_t tail2;

    ProtocolFrame() : header1(FRAME_HEADER_1), header2(FRAME_HEADER_2),
                      command(0), motor_id(0),
                      tail1(FRAME_TAIL_1), tail2(FRAME_TAIL_2) {}
};

/**
 * @brief 协议帧构建器
 */
class FrameBuilder {
public:
    /**
     * @brief 构建设置电机名称帧
     * @param motor_id 电机ID (1-12)
     * @param name 电机名称字符串
     * @return 完整的数据帧
     */
    static std::vector<uint8_t> buildSetNameFrame(uint8_t motor_id, const std::string& name) {
        validateMotorId(motor_id);
        std::vector<uint8_t> data(name.begin(), name.end());
        return buildFrame(CommandType::SET_NAME, motor_id, data);
    }

    /**
     * @brief 构建速度控制帧
     * @param motor_id 电机ID (1-12)
     * @param speed 速度值 (turns/s)
     * @return 完整的数据帧
     */
    static std::vector<uint8_t> buildSpeedFrame(uint8_t motor_id, float speed) {
        validateMotorId(motor_id);
        std::vector<uint8_t> data = floatToBytes(speed);
        return buildFrame(CommandType::SPEED, motor_id, data);
    }

    /**
     * @brief 构建力矩控制帧
     * @param motor_id 电机ID (1-12)
     * @param torque 力矩值 (Nm)
     * @return 完整的数据帧
     */
    static std::vector<uint8_t> buildTorqueFrame(uint8_t motor_id, float torque) {
        validateMotorId(motor_id);
        std::vector<uint8_t> data = floatToBytes(torque);
        return buildFrame(CommandType::TORQUE, motor_id, data);
    }

    /**
     * @brief 构建位置控制帧
     * @param motor_id 电机ID (1-12)
     * @param position 位置值 (turns)
     * @param vel_ff 速度前馈 (0.001 turns/s)
     * @param torque_ff 力矩前馈 (0.001 Nm)
     * @return 完整的数据帧
     */
    static std::vector<uint8_t> buildPositionFrame(uint8_t motor_id, float position,
                                                    int16_t vel_ff = 0, int16_t torque_ff = 0) {
        validateMotorId(motor_id);
        std::vector<uint8_t> data = floatToBytes(position);
        auto vel_bytes = int16ToBytes(vel_ff);
        auto torque_bytes = int16ToBytes(torque_ff);
        data.insert(data.end(), vel_bytes.begin(), vel_bytes.end());
        data.insert(data.end(), torque_bytes.begin(), torque_bytes.end());
        return buildFrame(CommandType::POSITION, motor_id, data);
    }

    /**
     * @brief 构建MIT控制模式帧
     * @param motor_id 电机ID (1-12)
     * @param position 位置值 (turns)
     * @param velocity 速度前馈 (turns/s)
     * @param kp 比例增益 (0-500)
     * @param kd 微分增益 (0-5)
     * @param torque 力矩前馈 (Nm)
     * @return 完整的数据帧
     */
    static std::vector<uint8_t> buildMitFrame(uint8_t motor_id, float position,
                                              float velocity, float kp, float kd, float torque) {
        validateMotorId(motor_id);
        validateMitParams(kp, kd);

        std::vector<uint8_t> data;
        auto pos_bytes = floatToBytes(position);
        auto vel_bytes = floatToBytes(velocity);
        auto kp_bytes = floatToBytes(kp);
        auto kd_bytes = floatToBytes(kd);
        auto torque_bytes = floatToBytes(torque);

        data.insert(data.end(), pos_bytes.begin(), pos_bytes.end());
        data.insert(data.end(), vel_bytes.begin(), vel_bytes.end());
        data.insert(data.end(), kp_bytes.begin(), kp_bytes.end());
        data.insert(data.end(), kd_bytes.begin(), kd_bytes.end());
        data.insert(data.end(), torque_bytes.begin(), torque_bytes.end());

        return buildFrame(CommandType::MIT_MODE, motor_id, data);
    }

private:
    /**
     * @brief 构建完整帧
     */
    static std::vector<uint8_t> buildFrame(CommandType cmd, uint8_t motor_id,
                                           const std::vector<uint8_t>& data) {
        std::vector<uint8_t> frame;
        frame.reserve(6 + data.size());  // 头2 + 命令1 + ID1 + 数据N + 尾2

        frame.push_back(FRAME_HEADER_1);
        frame.push_back(FRAME_HEADER_2);
        frame.push_back(static_cast<uint8_t>(cmd));
        frame.push_back(motor_id);
        frame.insert(frame.end(), data.begin(), data.end());
        frame.push_back(FRAME_TAIL_1);
        frame.push_back(FRAME_TAIL_2);

        return frame;
    }

    /**
     * @brief float转字节 (小端模式)
     */
    static std::vector<uint8_t> floatToBytes(float value) {
        std::vector<uint8_t> bytes(4);
        std::memcpy(bytes.data(), &value, 4);
        return bytes;
    }

    /**
     * @brief int16转字节 (小端模式)
     */
    static std::vector<uint8_t> int16ToBytes(int16_t value) {
        std::vector<uint8_t> bytes(2);
        std::memcpy(bytes.data(), &value, 2);
        return bytes;
    }

    /**
     * @brief 验证电机ID
     */
    static void validateMotorId(uint8_t motor_id) {
        if (motor_id < MIN_MOTOR_ID || motor_id > MAX_MOTOR_ID) {
            throw std::invalid_argument("Motor ID must be between 1 and 12");
        }
    }

    /**
     * @brief 验证MIT模式参数
     */
    static void validateMitParams(float kp, float kd) {
        if (kp < MIT_KP_MIN || kp > MIT_KP_MAX) {
            throw std::invalid_argument("Kp must be between 0 and 500");
        }
        if (kd < MIT_KD_MIN || kd > MIT_KD_MAX) {
            throw std::invalid_argument("Kd must be between 0 and 5");
        }
    }
};

} // namespace motor

#endif // UART_PROTOCOL_H

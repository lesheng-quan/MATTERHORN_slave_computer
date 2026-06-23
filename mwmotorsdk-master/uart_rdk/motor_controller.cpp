/**
 * @file motor_controller.cpp
 * @brief 电机控制器类实现
 */

#include "motor_controller.h"
#include <iostream>

namespace motor {

MotorController::MotorController(const std::string& device, const SerialConfig& config) {
    connect(device, config);
}

void MotorController::connect(const std::string& device, const SerialConfig& config) {
    serial_port_ = std::make_unique<SerialPort>(device, config);
    initializeMotorStates();
    std::cout << "Connected to " << device << " at " << config.baud_rate << " baud" << std::endl;
}

void MotorController::disconnect() {
    if (serial_port_) {
        serial_port_->close();
        serial_port_.reset();
    }
}

bool MotorController::isConnected() const {
    return serial_port_ && serial_port_->isOpen();
}

void MotorController::initializeMotorStates() {
    motor_states_.clear();
    for (uint8_t i = MIN_MOTOR_ID; i <= MAX_MOTOR_ID; ++i) {
        MotorState state;
        state.id = i;
        state.name = "Motor_" + std::to_string(i);
        state.is_active = false;
        state.last_position = 0.0f;
        state.last_velocity = 0.0f;
        state.last_torque = 0.0f;
        motor_states_.push_back(state);
    }
}

ssize_t MotorController::setMotorName(uint8_t motor_id, const std::string& name) {
    auto frame = FrameBuilder::buildSetNameFrame(motor_id, name);
    ssize_t sent = sendRawFrame(frame);
    if (sent > 0 && motor_id >= MIN_MOTOR_ID && motor_id <= MAX_MOTOR_ID) {
        motor_states_[motor_id - 1].name = name;
    }
    return sent;
}

ssize_t MotorController::setSpeed(uint8_t motor_id, float speed) {
    auto frame = FrameBuilder::buildSpeedFrame(motor_id, speed);
    ssize_t sent = sendRawFrame(frame);
    if (sent > 0 && motor_id >= MIN_MOTOR_ID && motor_id <= MAX_MOTOR_ID) {
        motor_states_[motor_id - 1].last_velocity = speed;
        motor_states_[motor_id - 1].is_active = true;
    }
    return sent;
}

ssize_t MotorController::setTorque(uint8_t motor_id, float torque) {
    auto frame = FrameBuilder::buildTorqueFrame(motor_id, torque);
    ssize_t sent = sendRawFrame(frame);
    if (sent > 0 && motor_id >= MIN_MOTOR_ID && motor_id <= MAX_MOTOR_ID) {
        motor_states_[motor_id - 1].last_torque = torque;
        motor_states_[motor_id - 1].is_active = true;
    }
    return sent;
}

ssize_t MotorController::setPosition(uint8_t motor_id, float position,
                                     int16_t vel_ff, int16_t torque_ff) {
    auto frame = FrameBuilder::buildPositionFrame(motor_id, position, vel_ff, torque_ff);
    ssize_t sent = sendRawFrame(frame);
    if (sent > 0 && motor_id >= MIN_MOTOR_ID && motor_id <= MAX_MOTOR_ID) {
        motor_states_[motor_id - 1].last_position = position;
        motor_states_[motor_id - 1].is_active = true;
    }
    return sent;
}

ssize_t MotorController::setMitMode(uint8_t motor_id, float position,
                                    float velocity, float kp, float kd, float torque) {
    auto frame = FrameBuilder::buildMitFrame(motor_id, position, velocity, kp, kd, torque);
    ssize_t sent = sendRawFrame(frame);
    if (sent > 0 && motor_id >= MIN_MOTOR_ID && motor_id <= MAX_MOTOR_ID) {
        motor_states_[motor_id - 1].last_position = position;
        motor_states_[motor_id - 1].last_velocity = velocity;
        motor_states_[motor_id - 1].last_torque = torque;
        motor_states_[motor_id - 1].is_active = true;
    }
    return sent;
}

ssize_t MotorController::sendRawFrame(const std::vector<uint8_t>& frame) {
    if (!isConnected()) {
        throw SerialException("Not connected to serial port");
    }

    ssize_t sent = serial_port_->write(frame);

    // 打印发送的数据 (调试用)
    std::cout << "TX [" << sent << " bytes]: ";
    for (auto byte : frame) {
        printf("%02X ", byte);
    }
    std::cout << std::endl;

    return sent;
}

std::vector<uint8_t> MotorController::readResponse(size_t max_size) {
    if (!isConnected()) {
        throw SerialException("Not connected to serial port");
    }

    auto data = serial_port_->read(max_size);

    if (!data.empty()) {
        // 打印接收的数据 (调试用)
        std::cout << "RX [" << data.size() << " bytes]: ";
        for (auto byte : data) {
            printf("%02X ", byte);
        }
        std::cout << std::endl;

        // 调用回调函数
        if (response_callback_) {
            response_callback_(data);
        }
    }

    return data;
}

const MotorState& MotorController::getMotorState(uint8_t motor_id) const {
    if (motor_id < MIN_MOTOR_ID || motor_id > MAX_MOTOR_ID) {
        throw std::invalid_argument("Invalid motor ID");
    }
    return motor_states_[motor_id - 1];
}

} // namespace motor

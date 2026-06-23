/**
 * @file main.cpp
 * @brief 电机控制串口通信程序示例
 *
 * 使用方法:
 *   ./motor_control <串口设备> [命令] [参数...]
 *
 * 示例:
 *   ./motor_control /dev/ttyUSB0 speed 1 10.0      # 设置1号电机速度为10 turns/s
 *   ./motor_control /dev/ttyUSB0 torque 2 0.5     # 设置2号电机力矩为0.5 Nm
 *   ./motor_control /dev/ttyUSB0 position 3 5.0   # 设置3号电机位置为5圈
 *   ./motor_control /dev/ttyUSB0 mit 4 0 0 10 0.5 0  # MIT模式控制4号电机
 */

#include "motor_controller.h"
#include <iostream>
#include <iomanip>
#include <cstring>
#include <csignal>
#include <atomic>

using namespace motor;

// 全局控制器指针 (用于信号处理)
std::atomic<bool> running(true);

void signalHandler(int signum) {
    std::cout << "\nReceived signal " << signum << ", exiting..." << std::endl;
    running = false;
}

void printUsage(const char* program) {
    std::cout << "Motor Control Program\n"
              << "=====================\n\n"
              << "Usage: " << program << " <serial_device> [command] [args...]\n\n"
              << "Commands:\n"
              << "  speed <motor_id> <value>              - Set speed (turns/s)\n"
              << "  torque <motor_id> <value>             - Set torque (Nm)\n"
              << "  position <motor_id> <value> [vel_ff] [torque_ff] - Set position (turns)\n"
              << "  mit <motor_id> <pos> <vel> <kp> <kd> <torque> - MIT mode control\n"
              << "  name <motor_id> <name>                - Set motor name\n"
              << "  interactive                           - Interactive mode\n"
              << "  test                                  - Run test sequence\n\n"
              << "Examples:\n"
              << "  " << program << " /dev/ttyUSB0 speed 1 10.0\n"
              << "  " << program << " /dev/ttyUSB0 torque 2 0.5\n"
              << "  " << program << " /dev/ttyUSB0 position 3 5.0\n"
              << "  " << program << " /dev/ttyUSB0 mit 4 0 0 10 0.5 0\n"
              << "  " << program << " /dev/ttyUSB0 interactive\n"
              << std::endl;
}

void interactiveMode(MotorController& controller) {
    std::cout << "\nInteractive Mode (type 'help' for commands, 'quit' to exit)\n"
              << std::endl;

    std::string cmd;
    while (running) {
        std::cout << "> ";
        if (!std::getline(std::cin, cmd)) break;

        if (cmd.empty()) continue;

        // 解析命令
        std::istringstream iss(cmd);
        std::string action;
        iss >> action;

        if (action == "quit" || action == "exit") {
            break;
        }
        else if (action == "help") {
            std::cout << "Commands:\n"
                      << "  speed <id> <value>        - Set speed\n"
                      << "  torque <id> <value>       - Set torque\n"
                      << "  position <id> <value>     - Set position\n"
                      << "  mit <id> <p> <v> <kp> <kd> <t> - MIT mode\n"
                      << "  name <id> <name>          - Set name\n"
                      << "  status                    - Show motor status\n"
                      << "  quit                      - Exit\n"
                      << std::endl;
        }
        else if (action == "status") {
            std::cout << "\nMotor Status:\n";
            for (const auto& state : controller.getAllMotorStates()) {
                std::cout << "  Motor " << (int)state.id << ": "
                          << state.name
                          << " [pos=" << state.last_position
                          << ", vel=" << state.last_velocity
                          << ", torque=" << state.last_torque << "]\n";
            }
            std::cout << std::endl;
        }
        else if (action == "speed") {
            uint8_t id; float value;
            if (iss >> id >> value) {
                controller.setSpeed(id, value);
            } else {
                std::cout << "Usage: speed <motor_id> <value>" << std::endl;
            }
        }
        else if (action == "torque") {
            uint8_t id; float value;
            if (iss >> id >> value) {
                controller.setTorque(id, value);
            } else {
                std::cout << "Usage: torque <motor_id> <value>" << std::endl;
            }
        }
        else if (action == "position") {
            uint8_t id; float value;
            int16_t vel_ff = 0, torque_ff = 0;
            if (iss >> id >> value) {
                iss >> vel_ff >> torque_ff;
                controller.setPosition(id, value, vel_ff, torque_ff);
            } else {
                std::cout << "Usage: position <motor_id> <value> [vel_ff] [torque_ff]" << std::endl;
            }
        }
        else if (action == "mit") {
            uint8_t id; float pos, vel, kp, kd, torque;
            if (iss >> id >> pos >> vel >> kp >> kd >> torque) {
                controller.setMitMode(id, pos, vel, kp, kd, torque);
            } else {
                std::cout << "Usage: mit <motor_id> <pos> <vel> <kp> <kd> <torque>" << std::endl;
            }
        }
        else if (action == "name") {
            uint8_t id; std::string name;
            if (iss >> id >> name) {
                controller.setMotorName(id, name);
            } else {
                std::cout << "Usage: name <motor_id> <name>" << std::endl;
            }
        }
        else {
            std::cout << "Unknown command: " << action << std::endl;
        }
    }
}

void runTestSequence(MotorController& controller) {
    std::cout << "\nRunning test sequence...\n" << std::endl;

    // 测试速度控制
    std::cout << "1. Testing speed control..." << std::endl;
    controller.setSpeed(1, 5.0f);
    usleep(100000);

    // 测试力矩控制
    std::cout << "2. Testing torque control..." << std::endl;
    controller.setTorque(2, 0.3f);
    usleep(100000);

    // 测试位置控制
    std::cout << "3. Testing position control..." << std::endl;
    controller.setPosition(3, 2.0f);
    usleep(100000);

    // 测试MIT模式
    std::cout << "4. Testing MIT mode..." << std::endl;
    controller.setMitMode(4, 0.0f, 0.0f, 10.0f, 0.5f, 0.0f);
    usleep(100000);

    // 测试设置名称
    std::cout << "5. Testing name setting..." << std::endl;
    controller.setMotorName(1, "TestMotor_1");

    std::cout << "\nTest sequence completed." << std::endl;
}

int main(int argc, char* argv[]) {
    // 注册信号处理
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    std::string device = argv[1];

    try {
        // 创建控制器并连接
        SerialConfig config;
        config.baud_rate = B115200;
        config.timeout_ms = 1000;

        MotorController controller(device, config);

        if (argc < 3) {
            // 无命令，进入交互模式
            interactiveMode(controller);
            return 0;
        }

        std::string command = argv[2];

        if (command == "interactive") {
            interactiveMode(controller);
        }
        else if (command == "test") {
            runTestSequence(controller);
        }
        else if (command == "speed" && argc >= 5) {
            uint8_t motor_id = std::stoi(argv[3]);
            float speed = std::stof(argv[4]);
            controller.setSpeed(motor_id, speed);
        }
        else if (command == "torque" && argc >= 5) {
            uint8_t motor_id = std::stoi(argv[3]);
            float torque = std::stof(argv[4]);
            controller.setTorque(motor_id, torque);
        }
        else if (command == "position" && argc >= 5) {
            uint8_t motor_id = std::stoi(argv[3]);
            float position = std::stof(argv[4]);
            int16_t vel_ff = (argc > 5) ? std::stoi(argv[5]) : 0;
            int16_t torque_ff = (argc > 6) ? std::stoi(argv[6]) : 0;
            controller.setPosition(motor_id, position, vel_ff, torque_ff);
        }
        else if (command == "mit" && argc >= 9) {
            uint8_t motor_id = std::stoi(argv[3]);
            float pos = std::stof(argv[4]);
            float vel = std::stof(argv[5]);
            float kp = std::stof(argv[6]);
            float kd = std::stof(argv[7]);
            float torque = std::stof(argv[8]);
            controller.setMitMode(motor_id, pos, vel, kp, kd, torque);
        }
        else if (command == "name" && argc >= 5) {
            uint8_t motor_id = std::stoi(argv[3]);
            std::string name = argv[4];
            controller.setMotorName(motor_id, name);
        }
        else {
            std::cerr << "Invalid command or arguments" << std::endl;
            printUsage(argv[0]);
            return 1;
        }

    } catch (const SerialException& e) {
        std::cerr << "Serial Error: " << e.what() << std::endl;
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}

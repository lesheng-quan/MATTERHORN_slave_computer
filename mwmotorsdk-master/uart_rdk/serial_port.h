/**
 * @file serial_port.h
 * @brief Linux串口通信类
 */

#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <string>
#include <vector>
#include <stdexcept>
#include <termios.h>

namespace motor {

/**
 * @brief 串口配置参数
 */
struct SerialConfig {
    int baud_rate = B115200;      // 波特率
    int data_bits = CS8;          // 数据位
    int stop_bits = 1;            // 停止位
    bool parity = false;          // 校验位
    int timeout_ms = 1000;        // 读超时(毫秒)
    bool blocking = false;        // 是否阻塞模式
};

/**
 * @brief 串口异常类
 */
class SerialException : public std::runtime_error {
public:
    explicit SerialException(const std::string& msg)
        : std::runtime_error("Serial Error: " + msg) {}
};

/**
 * @brief Linux串口通信类
 */
class SerialPort {
public:
    /**
     * @brief 默认构造函数
     */
    SerialPort() : fd_(-1), is_open_(false) {}

    /**
     * @brief 构造并打开串口
     * @param device 串口设备路径 (如 /dev/ttyUSB0)
     * @param config 串口配置
     */
    SerialPort(const std::string& device, const SerialConfig& config = SerialConfig())
        : fd_(-1), is_open_(false) {
        open(device, config);
    }

    /**
     * @brief 析构函数，自动关闭串口
     */
    ~SerialPort() {
        close();
    }

    // 禁止拷贝
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // 允许移动
    SerialPort(SerialPort&& other) noexcept;
    SerialPort& operator=(SerialPort&& other) noexcept;

    /**
     * @brief 打开串口
     * @param device 串口设备路径
     * @param config 串口配置
     */
    void open(const std::string& device, const SerialConfig& config = SerialConfig());

    /**
     * @brief 关闭串口
     */
    void close();

    /**
     * @brief 检查串口是否已打开
     */
    bool isOpen() const { return is_open_; }

    /**
     * @brief 获取文件描述符
     */
    int getFd() const { return fd_; }

    /**
     * @brief 发送数据
     * @param data 要发送的数据
     * @return 实际发送的字节数
     */
    ssize_t write(const std::vector<uint8_t>& data);

    /**
     * @brief 发送数据 (指针版本)
     * @param data 数据指针
     * @param size 数据大小
     * @return 实际发送的字节数
     */
    ssize_t write(const uint8_t* data, size_t size);

    /**
     * @brief 接收数据
     * @param max_size 最大接收字节数
     * @return 接收到的数据
     */
    std::vector<uint8_t> read(size_t max_size = 256);

    /**
     * @brief 接收数据到缓冲区
     * @param buffer 接收缓冲区
     * @param size 缓冲区大小
     * @return 实际接收的字节数
     */
    ssize_t read(uint8_t* buffer, size_t size);

    /**
     * @brief 清空缓冲区
     */
    void flush();

    /**
     * @brief 设置超时时间
     * @param timeout_ms 超时时间(毫秒)
     */
    void setTimeout(int timeout_ms);

    /**
     * @brief 获取当前配置
     */
    const SerialConfig& getConfig() const { return config_; }

    /**
     * @brief 获取设备路径
     */
    const std::string& getDevice() const { return device_; }

private:
    int fd_;                // 文件描述符
    bool is_open_;          // 是否已打开
    std::string device_;    // 设备路径
    SerialConfig config_;   // 配置参数
    termios old_options_;   // 原始配置(用于恢复)

    /**
     * @brief 配置串口参数
     */
    void configurePort(const SerialConfig& config);
};

} // namespace motor

#endif // SERIAL_PORT_H
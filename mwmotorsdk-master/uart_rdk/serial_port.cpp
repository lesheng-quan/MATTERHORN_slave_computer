/**
 * @file serial_port.cpp
 * @brief Linux串口通信类实现
 */

#include "serial_port.h"
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <system_error>
#include <poll.h>

namespace motor {

SerialPort::SerialPort(SerialPort&& other) noexcept
    : fd_(other.fd_), is_open_(other.is_open_),
      device_(std::move(other.device_)), config_(other.config_),
      old_options_(other.old_options_) {
    other.fd_ = -1;
    other.is_open_ = false;
}

SerialPort& SerialPort::operator=(SerialPort&& other) noexcept {
    if (this != &other) {
        close();
        fd_ = other.fd_;
        is_open_ = other.is_open_;
        device_ = std::move(other.device_);
        config_ = other.config_;
        old_options_ = other.old_options_;
        other.fd_ = -1;
        other.is_open_ = false;
    }
    return *this;
}

void SerialPort::open(const std::string& device, const SerialConfig& config) {
    if (is_open_) {
        close();
    }

    device_ = device;
    config_ = config;

    // 打开串口设备
    int flags = O_RDWR | O_NOCTTY;
    if (!config.blocking) {
        flags |= O_NONBLOCK;
    }

    fd_ = ::open(device.c_str(), flags);
    if (fd_ < 0) {
        throw SerialException("Failed to open device: " + device +
                              " (" + std::strerror(errno) + ")");
    }

    // 保存原始配置
    if (tcgetattr(fd_, &old_options_) != 0) {
        ::close(fd_);
        fd_ = -1;
        throw SerialException("Failed to get serial attributes: " +
                              std::string(std::strerror(errno)));
    }

    // 配置串口
    configurePort(config);
    is_open_ = true;
}

void SerialPort::close() {
    if (is_open_ && fd_ >= 0) {
        // 恢复原始配置
        tcsetattr(fd_, TCSANOW, &old_options_);
        ::close(fd_);
        fd_ = -1;
        is_open_ = false;
    }
}

void SerialPort::configurePort(const SerialConfig& config) {
    termios options = {};
;

    // 获取当前配置
    if (tcgetattr(fd_, &options) != 0) {
        throw SerialException("Failed to get serial attributes");
    }

    // 设置波特率
    cfsetispeed(&options, config.baud_rate);
    cfsetospeed(&options, config.baud_rate);

    // 设置控制模式
    options.c_cflag |= (CLOCAL | CREAD);  // 启用接收，忽略调制解调器状态

    // 数据位
    options.c_cflag &= ~CSIZE;  // 清除数据位设置
    switch (config.data_bits) {
        case 5: options.c_cflag |= CS5; break;
        case 6: options.c_cflag |= CS6; break;
        case 7: options.c_cflag |= CS7; break;
        case 8:
        default: options.c_cflag |= CS8; break;
    }

    // 校验位
    if (config.parity) {
        options.c_cflag |= PARENB;   // 启用校验
        options.c_cflag &= ~PARODD;  // 偶校验
    } else {
        options.c_cflag &= ~PARENB;  // 禁用校验
    }

    // 停止位
    if (config.stop_bits == 2) {
        options.c_cflag |= CSTOPB;
    } else {
        options.c_cflag &= ~CSTOPB;
    }

    // 禁用硬件流控
    options.c_cflag &= ~CRTSCTS;

    // 设置本地模式
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);

    // 设置输入模式 (禁用特殊处理)
    options.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | INLCR |
                         ICRNL | IGNCR | PARMRK);

    // 设置输出模式 (原始输出)
    options.c_oflag &= ~OPOST;

    // 设置超时 (VTIME: 0.1秒单位, VMIN: 最小字符数)
    options.c_cc[VTIME] = config.timeout_ms / 100;  // 转换为0.1秒单位
    options.c_cc[VMIN] = 0;

    // 应用配置
    if (tcsetattr(fd_, TCSANOW, &options) != 0) {
        throw SerialException("Failed to set serial attributes: " +
                              std::string(std::strerror(errno)));
    }

    // 清空缓冲区
    tcflush(fd_, TCIOFLUSH);
}

ssize_t SerialPort::write(const std::vector<uint8_t>& data) {
    return write(data.data(), data.size());
}

ssize_t SerialPort::write(const uint8_t* data, size_t size) {
    if (!is_open_) {
        throw SerialException("Serial port is not open");
    }

    ssize_t bytes_written = ::write(fd_, data, size);
    if (bytes_written < 0) {
        throw SerialException("Write failed: " + std::string(std::strerror(errno)));
    }

    return bytes_written;
}

std::vector<uint8_t> SerialPort::read(size_t max_size) {
    std::vector<uint8_t> buffer(max_size);
    ssize_t bytes_read = read(buffer.data(), max_size);
    buffer.resize(bytes_read > 0 ? bytes_read : 0);
    return buffer;
}

ssize_t SerialPort::read(uint8_t* buffer, size_t size) {
    if (!is_open_) {
        throw SerialException("Serial port is not open");
    }

    // 使用poll等待数据
    struct pollfd pfd = {};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    int ret = poll(&pfd, 1, config_.timeout_ms);
    if (ret < 0) {
        throw SerialException("Poll failed: " + std::string(std::strerror(errno)));
    }
    if (ret == 0) {
        return 0;  // 超时
    }

    ssize_t bytes_read = ::read(fd_, buffer, size);
    if (bytes_read < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        throw SerialException("Read failed: " + std::string(std::strerror(errno)));
    }

    return bytes_read;
}

void SerialPort::flush() {
    if (is_open_) {
        tcflush(fd_, TCIOFLUSH);
    }
}

void SerialPort::setTimeout(int timeout_ms) {
    config_.timeout_ms = timeout_ms;

    if (is_open_) {
        termios options = {};
;
        if (tcgetattr(fd_, &options) == 0) {
            options.c_cc[VTIME] = timeout_ms / 100;
            tcsetattr(fd_, TCSANOW, &options);
        }
    }
}

} // namespace motor

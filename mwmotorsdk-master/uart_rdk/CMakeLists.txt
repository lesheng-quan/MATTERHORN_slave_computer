cmake_minimum_required(VERSION 3.10)
project(motor_control VERSION 1.0.0 LANGUAGES CXX)

# C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 编译选项
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

# 源文件
set(SOURCES
    main.cpp
    serial_port.cpp
    motor_controller.cpp
)

# 头文件
set(HEADERS
    uart_protocol.h
    serial_port.h
    motor_controller.h
)

# 可执行文件
add_executable(motor_control ${SOURCES} ${HEADERS})

# 链接库 (Linux串口需要)
target_link_libraries(motor_control PRIVATE)

# 安装目标
install(TARGETS motor_control DESTINATION bin)

# 打印构建信息
message(STATUS "=== Motor Control Build Configuration ===")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Build Type: ${CMAKE_BUILD_TYPE}")
message(STATUS "Install Prefix: ${CMAKE_INSTALL_PREFIX}")

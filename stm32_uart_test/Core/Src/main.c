/**
 * @file main.c
 * @brief STM32 UART1 接收测试程序 — 模拟电机反馈
 *
 * 功能:
 *   1. UART1 中断接收 PC 端 keyboard_uart 工具下发的 AA 55 键盘速度帧
 *   2. 解析帧、验证 CRC16、提取速度指令
 *   3. 模拟 12 个 MIT 电机，用固定值组装 AA AA 上行帧
 *   4. 通过 UART1 中断发送回复给 PC
 *
 * 下行协议 (PC → STM32):
 *   0xAA 0x55 | LEN | TYPE(0x02) | SEQ | PAYLOAD(26B) | CRC16 | 0x0D 0x0A
 *
 * 上行协议 (STM32 → PC):
 *   0xAA 0xAA | 0x83 | 12×(pos+vel+torque)f32 | 0x55 0x55  (MIT电机状态)
 *   0xAA 0xAA | 0x82 | 12×(err+state+flags+life) | 0x55 0x55  (心跳)
 *
 * 硬件要求:
 *   - STM32F4 / STM32H7 / STM32G4 系列 (HAL 库)
 *   - UART1 TX: PA9, RX: PA10 (默认引脚)
 *   - 波特率: 1.5M (与 PC 工具默认一致)
 *   - LED: 板载 LED (如 PC13) 用于指示通讯状态
 *
 * 使用方法:
 *   1. STM32CubeMX 生成工程，配置 UART1:
 *      - Mode: Asynchronous
 *      - Baud: 1500000 (1.5M)
 *      - Word Length: 8 Bits
 *      - Parity: None
 *      - Stop Bits: 1
 *      - NVIC: 使能 USART1 global interrupt
 *   2. 将本文件替换生成的 main.c
 *   3. 将 frame_protocol.h 放入 Core/Inc/
 *   4. 编译烧录
 *   5. PC 端运行: ./keyboard_uart /dev/ttyUSB0
 */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "frame_protocol.h"

#include <stdio.h>
#include <string.h>

/* 如果你的 HAL 库版本不同，可能需要调整以下头文件 */
/* 典型 STM32F4 项目需要 stm32f4xx_hal.h，这里用通用的 main.h 替代 */

/* ========================================================================== */
/* 私有宏定义                                                                */
/* ========================================================================== */

/* UART 接收缓冲区: 一次中断接收 1 字节，在回调中喂入解析器 */
#define UART_RX_BUF_SIZE    1       /* 逐字节接收 (简单可靠) */
#define UART_TX_BUF_SIZE    256     /* 发送缓冲区 */

#define MIT_FRAME_SIZE      149     /* AA AA 0x83 + 144B + 55 55 */
#define HB_FRAME_SIZE       89      /* AA AA 0x82 + 84B  + 55 55 */

/* 模拟电机固定值: 站立姿态的典型关节角度 */
/* FL(0-2): 前左髋、前左大腿、前左小腿 */
/* FR(3-5): 前右髋、前右大腿、前右小腿 */
/* RL(6-8): 后左髋、后左大腿、后左小腿 */
/* RR(9-11):后右髋、后右大腿、后右小腿 */

/* 固定电机位置 (rad): 模拟站立姿态 */
static const float SIM_POSITIONS[FP_MOTOR_COUNT] = {
     0.0f,  0.8f, -1.5f,   /* FL: 髋0°  大腿~46°  小腿~-86° */
     0.0f, -0.8f,  1.5f,   /* FR: 髋0°  大腿~-46° 小腿~86°  */
     0.0f,  0.8f, -1.5f,   /* RL: 髋0°  大腿~46°  小腿~-86° */
     0.0f, -0.8f,  1.5f    /* RR: 髋0°  大腿~-46° 小腿~86°  */
};

/* 固定电机速度 (rad/s): 站立时静止 */
static const float SIM_VELOCITIES[FP_MOTOR_COUNT] = {0};

/* 固定电机扭矩 (Nm): 站立时小幅对抗重力 */
static const float SIM_TORQUES[FP_MOTOR_COUNT] = {
     0.0f,  3.0f, -1.5f,    /* FL */
     0.0f, -3.0f,  1.5f,    /* FR */
     0.0f,  3.0f, -1.5f,    /* RL */
     0.0f, -3.0f,  1.5f     /* RR */
};

/* ========================================================================== */
/* 私有变量                                                                  */
/* ========================================================================== */

UART_HandleTypeDef huart1;

/* ---- 接收相关 ---- */
static uint8_t         g_rx_byte;               /* 单字节接收缓冲 */
static RxParser        g_rx_parser;             /* 帧解析状态机 */

/* ---- 发送相关 ---- */
static uint8_t         g_tx_buf[UART_TX_BUF_SIZE];  /* 发送缓冲 */
static volatile uint8_t g_tx_busy = 0;              /* 发送忙标志 */

/* ---- 统计 ---- */
static volatile uint32_t g_rx_frame_count   = 0;   /* 接收到的有效帧数 */
static volatile uint32_t g_crc_error_count  = 0;   /* CRC 错误帧数 */
static volatile uint32_t g_tx_frame_count   = 0;   /* 发送帧数 */
static volatile uint32_t g_error_flags      = 0;   /* 错误标志位 */

/* 错误标志位 */
#define ERR_FLAG_UART_RX     (1 << 0)
#define ERR_FLAG_FRAME_OVF   (1 << 1)

/* ---- 最近一次接收的命令 ---- */
static KeyboardVelPayload g_last_cmd;
static uint8_t            g_last_seq = 0;
static volatile uint8_t   g_new_cmd_ready = 0;  /* 新命令标志 */

/* ---- LED 闪烁 ---- */
static volatile uint32_t g_led_tick = 0;

/* ========================================================================== */
/* 私有函数声明                                                              */
/* ========================================================================== */

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void LED_Init(void);
static void LED_On(void);
static void LED_Off(void);
static void LED_Toggle(void);

/* 协议处理 */
static void process_received_frame(const uint8_t *frame, uint16_t len);
static void send_mit_response(void);
static void send_heartbeat_response(void);
static void send_text_message(const char *msg);

/* 调试打印 (复用 UART1 TX 或使用 printf 重定向) */
#ifdef DEBUG_PRINTF
static void debug_printf(const char *fmt, ...);
#endif

/* ========================================================================== */
/* 主函数                                                                    */
/* ========================================================================== */

int main(void)
{
    /* ---- HAL 初始化 ---- */
    HAL_Init();
    SystemClock_Config();

    /* ---- 外设初始化 ---- */
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    LED_Init();

    /* ---- 解析器初始化 ---- */
    rx_parser_init(&g_rx_parser);

    /* ---- 启动 UART1 中断接收 (逐字节) ---- */
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);

    /* ---- 启动指示: LED 快闪 3 次 ---- */
    for (int i = 0; i < 3; i++) {
        LED_On();
        HAL_Delay(100);
        LED_Off();
        HAL_Delay(100);
    }

    /* ---- 发送启动消息 ---- */
    send_text_message("\r\n========================================\r\n");
    send_text_message(" STM32 UART Test - Motor Simulator\r\n");
    send_text_message(" Baud: 1.5M | Protocol: AA55/AAAA\r\n");
    send_text_message(" Waiting for keyboard velocity frames...\r\n");
    send_text_message("========================================\r\n\r\n");

    /* ---- 主循环 ---- */
    uint32_t last_heartbeat_tick = HAL_GetTick();

    while (1)
    {
        uint32_t now = HAL_GetTick();

        /* ---- 处理新接收的命令 ---- */
        if (g_new_cmd_ready) {
            g_new_cmd_ready = 0;

            /* 构建并发送 MIT 电机状态回复 */
            send_mit_response();

            /* LED 闪烁指示通讯活动 */
            LED_Toggle();
        }

        /* ---- 周期性发送心跳帧 (每 500ms) ---- */
        if (now - last_heartbeat_tick >= 500) {
            last_heartbeat_tick = now;
            send_heartbeat_response();
        }

        /* ---- 错误处理 ---- */
        if (g_error_flags) {
            /* 发生错误: LED 快闪 */
            LED_Toggle();
            HAL_Delay(50);
            LED_Toggle();
            g_error_flags = 0;  /* 清除错误标志 */
        }

        /* 让出 CPU */
        HAL_Delay(1);
    }
}

/* ========================================================================== */
/* 帧处理                                                                    */
/* ========================================================================== */

/**
 * @brief 处理接收到的完整 AA 55 帧
 *
 * 在 UART RX 中断回调中调用 (或主循环中处理标志位)
 *
 * @param frame  完整帧缓冲 (从 g_rx_parser.buf)
 * @param len    帧字节数 (g_rx_parser.idx)
 */
static void process_received_frame(const uint8_t *frame, uint16_t len)
{
    /* 基本帧头帧尾校验 */
    if (frame[0] != FP_HEADER1 || frame[1] != FP_HEADER2) return;
    if (len < 9) return;  /* 最小帧长 */

    /* CRC 校验 */
    if (!verify_crc(frame, len)) {
        g_crc_error_count++;
        return;
    }

    /* 提取类型 */
    uint8_t type = frame[3];  /* 跳过 header(2) + LEN(1) = offset 3 */

    switch (type) {

    case FP_TYPE_KEYBOARD_VEL: {
        /* 提取键盘速度指令 */
        uint8_t seq;
        KeyboardVelPayload payload;
        if (extract_keyboard_vel(frame, len, &seq, &payload)) {
            g_last_seq   = seq;
            g_last_cmd   = payload;
            g_new_cmd_ready = 1;
            g_rx_frame_count++;
        }
        break;
    }

    case FP_TYPE_HEARTBEAT:
    case FP_TYPE_CONTROL:
        /* 其他帧类型: 仅应答计数 */
        g_rx_frame_count++;
        break;

    default:
        /* 未知帧类型: 忽略 */
        break;
    }
}

/* ========================================================================== */
/* 发送函数                                                                  */
/* ========================================================================== */

/**
 * @brief 发送 MIT 电机状态帧 (模拟固定值)
 *
 * 帧格式: AA AA | 0x83 | 12×(pos+vel+torque)f32_le | 55 55
 */
static void send_mit_response(void)
{
    /* 构建电机状态数组 (固定值) */
    MotorState motors[FP_MOTOR_COUNT];
    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        motors[i].position = SIM_POSITIONS[i];
        motors[i].velocity = SIM_VELOCITIES[i];
        motors[i].torque   = SIM_TORQUES[i];
    }

    /* 组装帧 */
    uint16_t frame_len = build_mit_frame(motors, g_tx_buf);

    /* 等待上次发送完成 */
    uint32_t timeout = 10;
    while (g_tx_busy && timeout--) {
        HAL_Delay(1);
    }

    /* 中断发送 */
    g_tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart1, g_tx_buf, frame_len) != HAL_OK) {
        g_tx_busy = 0;
        g_error_flags |= ERR_FLAG_UART_RX;
    }
    g_tx_frame_count++;
}

/**
 * @brief 发送心跳状态帧 (模拟正常状态)
 */
static void send_heartbeat_response(void)
{
    HeartbeatState heartbeats[FP_MOTOR_COUNT];
    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        heartbeats[i].axis_error  = 0;              /* 无轴错误 */
        heartbeats[i].motor_state = 1;              /* 1 = 正常运行 */
        heartbeats[i].error_flags = 0;              /* 无错误标志 */
        heartbeats[i].life        = (uint8_t)((g_rx_frame_count + i) & 0xFF);  /* 生命值 */
    }

    uint16_t frame_len = build_heartbeat_frame(heartbeats, g_tx_buf);

    uint32_t timeout = 10;
    while (g_tx_busy && timeout--) {
        HAL_Delay(1);
    }

    g_tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart1, g_tx_buf, frame_len) != HAL_OK) {
        g_tx_busy = 0;
    }
    g_tx_frame_count++;
}

/**
 * @brief 发送文本消息 (调试用)
 *
 * 注意: 这会和二进制帧混在一起，仅用于启动/错误信息。
 * 在正常通讯期间不应使用此函数，以免破坏协议帧。
 */
static void send_text_message(const char *msg)
{
    uint16_t len = (uint16_t)strlen(msg);
    if (len > UART_TX_BUF_SIZE) len = UART_TX_BUF_SIZE;

    /* 阻塞发送 (文本消息不走中断，简单可靠) */
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, len, 100);
}

/* ========================================================================== */
/* UART 中断回调                                                             */
/* ========================================================================== */

/**
 * @brief UART RX 完成回调 (每收到 1 字节触发)
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    /* 将收到的字节喂入解析器 */
    if (rx_parser_feed(&g_rx_parser, g_rx_byte)) {
        /* 收到完整一帧! */
        process_received_frame(g_rx_parser.buf, g_rx_parser.idx);

        /* 重置解析器，准备下一帧 */
        rx_parser_init(&g_rx_parser);
    }

    /* 继续接收下一个字节 */
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
}

/**
 * @brief UART TX 完成回调
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    g_tx_busy = 0;
}

/**
 * @brief UART 错误回调
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    g_error_flags |= ERR_FLAG_UART_RX;

    /* 清除错误标志并重新开始接收 */
    __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE);
    HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
}

/* ========================================================================== */
/* SysTick 中断 (LED 闪烁)                                                   */
/* ========================================================================== */

void HAL_SYSTICK_Callback(void)
{
    g_led_tick++;
}

/* ========================================================================== */
/* 外设初始化                                                                */
/* ========================================================================== */

/**
 * @brief UART1 初始化: 1.5M baud, 8N1
 */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 1500000;   /* 1.5M, 与 PC 工具默认一致 */
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK) {
        /* 初始化失败: 进入死循环，LED 常亮指示错误 */
        while (1) {
            LED_On();
            HAL_Delay(200);
            LED_Off();
            HAL_Delay(200);
        }
    }

    /* 使能 UART1 中断 */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/**
 * @brief GPIO 初始化: LED (PC13)
 */
static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin   = LED_GPIO_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &GPIO_InitStruct);
}

/**
 * @brief LED 控制
 */
static void LED_Init(void)   { LED_Off(); }
static void LED_On(void)     { HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_RESET); }
static void LED_Off(void)    { HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_SET); }
static void LED_Toggle(void) { HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN); }

/**
 * @brief 系统时钟配置 (根据你的 MCU 调整)
 *
 * 这里以 STM32F407 168MHz 为例。
 * 如果用 CubeMX 生成，请替换为你实际的时钟配置。
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* ---- 使能 HSE (8MHz 外部晶振) 并配置 PLL ---- */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 336;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;   /* 168MHz */
    RCC_OscInitStruct.PLL.PLLQ       = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        while (1);
    }

    /* ---- 配置时钟树 ---- */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK
                                     | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1
                                     | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;     /* 168MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;       /*  42MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;       /*  84MHz */

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        while (1);
    }
}

/* ========================================================================== */
/* HAL UART MSP 回调                                                         */
/* ========================================================================== */

/**
 * @brief UART 底层硬件初始化 (由 HAL_UART_Init 自动调用)
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        /* 使能时钟 */
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        /* PA9: TX, PA10: RX */
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;      /* STM32F4 AF7 */
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        /* NVIC 在 MX_USART1_UART_Init 中配置 */
    }
}

/**
 * @brief UART 底层硬件反初始化
 */
void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        __HAL_RCC_USART1_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);
    }
}

/* ========================================================================== */
/* 硬件错误处理                                                              */
/* ========================================================================== */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        LED_Toggle();
        HAL_Delay(100);
    }
}

/* ========================================================================== */
/* 断言 (可选)                                                               */
/* ========================================================================== */

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    while (1);
}
#endif

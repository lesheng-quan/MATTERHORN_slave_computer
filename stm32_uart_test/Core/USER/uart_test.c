/**
 * @file uart_test.c
 * @brief UART1 接收测试 —— 解析 AA 55 帧，回复固定 MIT 电机状态
 *
 * 不定义 HAL 回调 (避免与 sim2real_bridge.c 冲突)。
 * 提供 UartTest_RxHandler / UartTest_TxHandler 供现有回调调用。
 */

#include "main.h"
#include "usart.h"
#include "frame_protocol.h"
#include "uart_test.h"

/* ========================================================================== */
/* 模拟电机固定值 (站立姿态)                                                  */
/* ========================================================================== */

/* 索引: FL(0-2) FR(3-5) RL(6-8) RR(9-11), 每腿: hip / thigh / calf */
static const float SIM_POSITIONS[FP_MOTOR_COUNT] = {
     0.0f,  0.8f, -1.5f,    /* FL */
     0.0f, -0.8f,  1.5f,    /* FR */
     0.0f,  0.8f, -1.5f,    /* RL */
     0.0f, -0.8f,  1.5f     /* RR */
};

static const float SIM_VELOCITIES[FP_MOTOR_COUNT] = {0};

static const float SIM_TORQUES[FP_MOTOR_COUNT] = {
     0.0f,  3.0f, -1.5f,
     0.0f, -3.0f,  1.5f,
     0.0f,  3.0f, -1.5f,
     0.0f, -3.0f,  1.5f
};

/* ========================================================================== */
/* 私有状态                                                                  */
/* ========================================================================== */

static RxParser        g_parser;

static uint8_t         g_tx_mit[FP_MIT_FRAME_SIZE];
static uint8_t         g_tx_hb[FP_HB_FRAME_SIZE];
static volatile uint8_t g_tx_busy = 0;

static volatile uint32_t g_rx_ok   = 0;
static volatile uint32_t g_crc_err = 0;
static volatile uint32_t g_tx_cnt  = 0;

static volatile uint8_t  g_new_cmd = 0;

/* ========================================================================== */
/* 私有函数                                                                  */
/* ========================================================================== */

static void process_frame(const uint8_t *frame, uint16_t len);
static void send_mit(void);
static void send_heartbeat(void);

/* ========================================================================== */
/* 公开 API                                                                  */
/* ========================================================================== */

void UartTest_Init(void)
{
    rx_parser_init(&g_parser);
    g_tx_busy = 0;
    /* HAL_UART_Receive_IT 由 sim2real_bridge.c 的 HAL_UART_RxCpltCallback 管理 */
}

void UartTest_Update(void)
{
    static uint32_t last_hb = 0;
    uint32_t now = HAL_GetTick();

    if (g_new_cmd) {
        g_new_cmd = 0;
        send_mit();
    }

    if (now - last_hb >= 500) {
        last_hb = now;
        send_heartbeat();
    }
}

void UartTest_RxHandler(uint8_t byte)
{
    if (rx_parser_feed(&g_parser, byte)) {
        process_frame(g_parser.buf, g_parser.idx);
        rx_parser_init(&g_parser);
    }
}

void UartTest_TxHandler(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        g_tx_busy = 0;
    }
}

uint32_t UartTest_GetRxCount(void)     { return g_rx_ok; }
uint32_t UartTest_GetTxCount(void)     { return g_tx_cnt; }
uint32_t UartTest_GetCrcErrCount(void) { return g_crc_err; }

/* ========================================================================== */
/* 帧处理                                                                    */
/* ========================================================================== */

static void process_frame(const uint8_t *frame, uint16_t len)
{
    if (len < 9) return;
    if (frame[0] != FP_HEADER1 || frame[1] != FP_HEADER2) return;

    if (!verify_crc(frame, len)) {
        g_crc_err++;
        return;
    }

    uint8_t type = frame[3];
    if (type == FP_TYPE_KEYBOARD_VEL) {
        uint8_t seq;
        KeyboardVelPayload payload;
        if (extract_keyboard_vel(frame, len, &seq, &payload)) {
            g_new_cmd = 1;
            g_rx_ok++;
        }
    } else {
        g_rx_ok++;
    }
}

/* ========================================================================== */
/* 上行帧发送                                                               */
/* ========================================================================== */

static void send_mit(void)
{
    MotorState motors[FP_MOTOR_COUNT];
    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        motors[i].position = SIM_POSITIONS[i];
        motors[i].velocity = SIM_VELOCITIES[i];
        motors[i].torque   = SIM_TORQUES[i];
    }

    uint16_t len = build_mit_frame(motors, g_tx_mit);

    uint32_t t = 10;
    while (g_tx_busy && t--) HAL_Delay(1);

    g_tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart1, g_tx_mit, len) != HAL_OK) {
        g_tx_busy = 0;
    }
    g_tx_cnt++;
}

static void send_heartbeat(void)
{
    HeartbeatState hb[FP_MOTOR_COUNT];
    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        hb[i].axis_error  = 0;
        hb[i].motor_state = 1;
        hb[i].error_flags = 0;
        hb[i].life        = (uint8_t)((g_rx_ok + i) & 0xFF);
    }

    uint16_t len = build_heartbeat_frame(hb, g_tx_hb);

    uint32_t t = 10;
    while (g_tx_busy && t--) HAL_Delay(1);

    g_tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart1, g_tx_hb, len) != HAL_OK) {
        g_tx_busy = 0;
    }
    g_tx_cnt++;
}

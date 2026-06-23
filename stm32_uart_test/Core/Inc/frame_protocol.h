/**
 * @file frame_protocol.h
 * @brief AA 55 / AA AA 帧协议定义 —— 与 PC 端 keyboard_uart 工具保持一致
 *
 * 下行 (PC → STM32): AA 55 | LEN | TYPE | SEQ | PAYLOAD | CRC16 | 0D 0A
 * 上行 (STM32 → PC): AA AA | TYPE | PAYLOAD | 55 55
 *
 * 参考: tools/keyboard_uart/frame_protocol.hpp
 *
 * 使用方法: 将此文件放入 Core/Inc/，在 main.c 或 stm32f4xx_it.c 中 #include
 */

#ifndef FRAME_PROTOCOL_H
#define FRAME_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 帧边界常量                                                                */
/* ========================================================================== */

/* ---- 下行帧 (PC → STM32) ---- */
#define FP_HEADER1      0xAA
#define FP_HEADER2      0x55
#define FP_TAIL1        0x0D
#define FP_TAIL2        0x0A

/* ---- 上行帧 (STM32 → PC) ---- */
#define FP_STM_HEADER0  0xAA
#define FP_STM_HEADER1  0xAA
#define FP_STM_TAIL0    0x55
#define FP_STM_TAIL1    0x55

/* ========================================================================== */
/* 帧类型                                                                    */
/* ========================================================================== */

#define FP_TYPE_HEARTBEAT    0x00   /* 心跳/状态 (PC侧下行)     */
#define FP_TYPE_CONTROL      0x01   /* 控制指令 (PC侧下行)      */
#define FP_TYPE_KEYBOARD_VEL 0x02   /* 键盘速度指令 (PC侧下行)  */
#define FP_STM_FB_HEARTBEAT  0x82   /* 心跳反馈 (STM32上行)    */
#define FP_STM_FB_MIT        0x83   /* MIT电机状态 (STM32上行) */

/* ========================================================================== */
/* 键盘速度载荷布局 (26 字节)                                                */
/* ========================================================================== */

#define FP_KV_PAYLOAD_SIZE   26
#define FP_KV_FRAME_LEN      (1 + 1 + FP_KV_PAYLOAD_SIZE + 2)  /* = 30 */

/* 控制模式 */
#define FP_CTRL_IDLE          0
#define FP_CTRL_STAND         1
#define FP_CTRL_RL            2
#define FP_CTRL_DAMPING       3

#pragma pack(push, 1)
typedef struct {
    uint8_t  ctrl_mode;        /* offset 0  */
    float    forward_vel;      /* offset 1  */
    float    side_vel;         /* offset 5  */
    float    turning_vel;      /* offset 9  */
    uint8_t  soft_stop_flag;   /* offset 13 */
    uint32_t timestamp_ms;     /* offset 14 */
    uint8_t  reserved[8];      /* offset 18 */
} KeyboardVelPayload;
#pragma pack(pop)

/* ========================================================================== */
/* MIT 电机状态 (12电机)                                                     */
/* ========================================================================== */

#define FP_MOTOR_COUNT       12
#define FP_MIT_FRAME_SIZE    149    /* AA AA + 0x83 + 144B + 55 55 */
#define FP_HB_FRAME_SIZE     89     /* AA AA + 0x82 +  84B + 55 55 */

#pragma pack(push, 1)
typedef struct {
    float position;   /* rad     */
    float velocity;   /* rad/s   */
    float torque;     /* Nm      */
} MotorState;

typedef struct {
    uint32_t axis_error;
    uint8_t  motor_state;
    uint8_t  error_flags;
    uint8_t  life;
} HeartbeatState;
#pragma pack(pop)

/* ========================================================================== */
/* 接收帧解析状态机 (AA 55 协议)                                              */
/* ========================================================================== */

#define RX_BUF_SIZE          128

typedef enum {
    RX_STATE_IDLE,        /* 等待 0xAA */
    RX_STATE_HEADER2,     /* 等待 0x55 */
    RX_STATE_REST,        /* 等待帧尾 (0D 0A) */
    RX_STATE_DONE         /* 完成一帧 */
} RxParseState;

typedef struct {
    RxParseState state;
    uint8_t      buf[RX_BUF_SIZE];
    uint16_t     idx;
    uint8_t      frame_len;
    uint16_t     data_start;
} RxParser;

/* ========================================================================== */
/* CRC16-CCITT  (poly=0x1021, init=0xFFFF, no reflect)                      */
/* ========================================================================== */

static inline uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(data[i]) << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/* ========================================================================== */
/* 解析器 API                                                                */
/* ========================================================================== */

static inline void rx_parser_init(RxParser *p)
{
    p->state      = RX_STATE_IDLE;
    p->idx        = 0;
    p->frame_len  = 0;
    p->data_start = 0;
}

/**
 * @brief 喂入一个字节。返回 1 表示收到完整帧，调用方处理完后应调用 rx_parser_init 重置。
 */
static inline int rx_parser_feed(RxParser *p, uint8_t byte)
{
    switch (p->state) {
    case RX_STATE_IDLE:
        if (byte == FP_HEADER1) {
            p->idx        = 0;
            p->buf[p->idx++] = byte;
            p->state      = RX_STATE_HEADER2;
        }
        break;

    case RX_STATE_HEADER2:
        if (byte == FP_HEADER2) {
            p->buf[p->idx++] = byte;
            p->data_start    = p->idx + 1;
            p->state         = RX_STATE_REST;
        } else if (byte == FP_HEADER1) {
            /* 连续 AA 字节: 以此为新的帧头开始 */
            p->idx        = 0;
            p->buf[p->idx++] = byte;
        } else {
            p->state = RX_STATE_IDLE;
        }
        break;

    case RX_STATE_REST: {
        if (p->idx >= RX_BUF_SIZE) {
            p->state = RX_STATE_IDLE;
            break;
        }
        p->buf[p->idx++] = byte;

        if (p->idx >= 3) {
            uint8_t  len_field = p->buf[2];
            uint16_t total     = (uint16_t)(2 + 1 + len_field + 2);

            if (p->idx >= total) {
                if (p->buf[total - 2] == FP_TAIL1 &&
                    p->buf[total - 1] == FP_TAIL2) {
                    p->state = RX_STATE_DONE;
                    return 1;
                } else {
                    p->state = RX_STATE_IDLE;
                }
            }
        }
        break;
    }

    case RX_STATE_DONE:
        p->state = RX_STATE_IDLE;
        break;
    }
    return 0;
}

/* ========================================================================== */
/* CRC 验证 & 帧提取                                                        */
/* ========================================================================== */

/**
 * @brief 验证 AA 55 帧 CRC16 (校验范围: TYPE 到 PAYLOAD 末)
 */
static inline int verify_crc(const uint8_t *frame, uint16_t total_len)
{
    if (total_len < 9) return 0;

    uint8_t  len_field  = frame[2];
    uint16_t data_len   = (uint16_t)len_field;
    if (data_len < 3) return 0;

    const uint8_t *data_start   = &frame[3];
    uint16_t       crc_data_len = data_len - 2;
    uint16_t       calc_crc     = crc16_ccitt(data_start, crc_data_len);

    uint16_t crc_pos = 3 + data_len - 2;
    uint16_t rcv_crc = (uint16_t)(frame[crc_pos])
                     | ((uint16_t)(frame[crc_pos + 1]) << 8);

    return (calc_crc == rcv_crc) ? 1 : 0;
}

/**
 * @brief 从 AA 55 帧中提取键盘速度载荷 (调用前应先用 verify_crc 确认)
 */
static inline int extract_keyboard_vel(const uint8_t *frame, uint16_t total_len,
                                        uint8_t *seq_out,
                                        KeyboardVelPayload *payload_out)
{
    if (total_len < 2 + 1 + 1 + 1 + FP_KV_PAYLOAD_SIZE + 2 + 2) return 0;
    if (frame[0] != FP_HEADER1 || frame[1] != FP_HEADER2) return 0;
    if (frame[3] != FP_TYPE_KEYBOARD_VEL) return 0;

    *seq_out = frame[4];
    memcpy(payload_out, &frame[5], sizeof(KeyboardVelPayload));
    return 1;
}

/* ========================================================================== */
/* 上行帧组装 (STM32 → PC)                                                  */
/* ========================================================================== */

/**
 * @brief 组装 MIT 电机状态帧 (0x83), 输出到 out (至少 149 字节)
 * @return 帧字节数 (149)
 */
static inline uint16_t build_mit_frame(const MotorState *motors, uint8_t *out)
{
    uint16_t idx = 0;
    out[idx++] = FP_STM_HEADER0;
    out[idx++] = FP_STM_HEADER1;
    out[idx++] = FP_STM_FB_MIT;

    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        memcpy(&out[idx], &motors[i].position, 4); idx += 4;
        memcpy(&out[idx], &motors[i].velocity, 4); idx += 4;
        memcpy(&out[idx], &motors[i].torque,   4); idx += 4;
    }

    out[idx++] = FP_STM_TAIL0;
    out[idx++] = FP_STM_TAIL1;
    return idx;
}

/**
 * @brief 组装心跳帧 (0x82), 输出到 out (至少 89 字节)
 * @return 帧字节数 (89)
 */
static inline uint16_t build_heartbeat_frame(const HeartbeatState *heartbeats,
                                              uint8_t *out)
{
    uint16_t idx = 0;
    out[idx++] = FP_STM_HEADER0;
    out[idx++] = FP_STM_HEADER1;
    out[idx++] = FP_STM_FB_HEARTBEAT;

    for (int i = 0; i < FP_MOTOR_COUNT; i++) {
        memcpy(&out[idx], &heartbeats[i].axis_error,  4); idx += 4;
        out[idx++] = heartbeats[i].motor_state;
        out[idx++] = heartbeats[i].error_flags;
        out[idx++] = heartbeats[i].life;
    }

    out[idx++] = FP_STM_TAIL0;
    out[idx++] = FP_STM_TAIL1;
    return idx;
}

#ifdef __cplusplus
}
#endif

#endif /* FRAME_PROTOCOL_H */

#ifndef __ARQ_PROTOCOL_H
#define __ARQ_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

/* 停等 ARQ 二进制帧协议常量 */
#define ARQ_FRAME_HEAD_1        0xAAU
#define ARQ_FRAME_HEAD_2        0x55U
#define ARQ_DATA_PAYLOAD_LEN    8U
#define ARQ_DATA_FRAME_LEN      13U   /* 2(Head) + 1(Seq) + 1(Len=8) + 8(Payload) + 1(Checksum) */

#define ARQ_ACK_PAYLOAD_LEN     1U
#define ARQ_ACK_CODE            0x06U
#define ARQ_ACK_FRAME_LEN       6U    /* 2(Head) + 1(Seq) + 1(Len=1) + 1(ACK=06) + 1(Checksum) */

#define ARQ_TIMEOUT_MS          400U  /* 单次发送等待 ACK 的总期限 (ms) */
#define ARQ_MAX_RETRIES         3U    /* 首次发送后最多重发 3 次（总计最多 4 次发送） */
#define ARQ_MAX_ATTEMPTS        (1U + ARQ_MAX_RETRIES)

typedef enum {
    ARQ_STATUS_OK = 0,
    ARQ_STATUS_TIMEOUT = 1,
    ARQ_STATUS_INVALID_ARG = 2
} ARQ_Status_t;

/* 流式 ACK 滑动匹配器（可容忍前导杂字节或过期/错误 ACK，收到完整有效 ACK 立即命中） */
typedef struct {
    uint8_t window[ARQ_ACK_FRAME_LEN];
    uint8_t count;
} ARQ_AckMatcher_t;

/* 传输层回调接口（目标板绑定 USART2 + FreeRTOS Tick，离线单测绑定仿真桩） */
typedef struct {
    void     (*flush_rx)(void *ctx);
    void     (*send_buf)(void *ctx, const uint8_t *buf, uint16_t len);
    int      (*try_read_byte)(void *ctx, uint8_t *out_byte);
    uint32_t (*get_tick_ms)(void *ctx);
    void     (*yield_ms)(void *ctx, uint32_t ms);
    void     (*on_attempt)(void *ctx, uint8_t attempt_idx); /* 0=首传, 1..3=重传 */
    void      *ctx;
} ARQ_Transport_t;

static inline uint8_t ARQ_CalcChecksum(uint8_t seq, uint8_t len, const uint8_t *payload)
{
    uint8_t sum = (uint8_t)(seq + len);
    uint8_t i;
    for (i = 0; i < len; i++) {
        sum = (uint8_t)(sum + payload[i]);
    }
    return sum;
}

static inline void ARQ_BuildDataFrame(uint8_t seq, const uint8_t payload[ARQ_DATA_PAYLOAD_LEN],
                                      uint8_t out_frame[ARQ_DATA_FRAME_LEN])
{
    uint8_t i;
    out_frame[0] = ARQ_FRAME_HEAD_1;
    out_frame[1] = ARQ_FRAME_HEAD_2;
    out_frame[2] = seq;
    out_frame[3] = ARQ_DATA_PAYLOAD_LEN;
    for (i = 0; i < ARQ_DATA_PAYLOAD_LEN; i++) {
        out_frame[4U + i] = payload[i];
    }
    out_frame[12] = ARQ_CalcChecksum(seq, ARQ_DATA_PAYLOAD_LEN, payload);
}

static inline uint8_t ARQ_ValidateAckFrame(const uint8_t frame[ARQ_ACK_FRAME_LEN], uint8_t expected_seq)
{
    uint8_t expected_cksum;
    if (frame[0] != ARQ_FRAME_HEAD_1 || frame[1] != ARQ_FRAME_HEAD_2) {
        return 0U;
    }
    if (frame[2] != expected_seq) {
        return 0U;
    }
    if (frame[3] != ARQ_ACK_PAYLOAD_LEN) {
        return 0U;
    }
    if (frame[4] != ARQ_ACK_CODE) {
        return 0U;
    }
    expected_cksum = (uint8_t)(frame[2] + frame[3] + frame[4]);
    return (frame[5] == expected_cksum) ? 1U : 0U;
}

static inline void ARQ_AckMatcher_Init(ARQ_AckMatcher_t *m)
{
    uint8_t i;
    for (i = 0; i < ARQ_ACK_FRAME_LEN; i++) {
        m->window[i] = 0U;
    }
    m->count = 0U;
}

static inline uint8_t ARQ_AckMatcher_FeedByte(ARQ_AckMatcher_t *m, uint8_t byte, uint8_t expected_seq)
{
    uint8_t i;
    if (m->count < ARQ_ACK_FRAME_LEN) {
        m->window[m->count++] = byte;
    } else {
        for (i = 0; i < ARQ_ACK_FRAME_LEN - 1U; i++) {
            m->window[i] = m->window[i + 1U];
        }
        m->window[ARQ_ACK_FRAME_LEN - 1U] = byte;
    }

    if (m->count == ARQ_ACK_FRAME_LEN) {
        return ARQ_ValidateAckFrame(m->window, expected_seq);
    }
    return 0U;
}

/*
 * 停等 ARQ 发送与重试：
 *   - 首次发送 + 最多 max_retries 次重发（max_retries=3 时总计最多 4 次发送）
 *   - 每次等待使用无符号差值 (now - start) < timeout_ms 的明确总期限（防 32-bit 计时回绕，
 *     且不会被逐字节到达重置超时）
 *   - 收到完整、序号/长度/类型/校验和均匹配的 ACK 后立即结束等待并返回 ARQ_STATUS_OK
 */
static inline ARQ_Status_t ARQ_SendWithRetry(const ARQ_Transport_t *t,
                                             const uint8_t *frame,
                                             uint16_t frame_len,
                                             uint8_t seq,
                                             uint32_t timeout_ms,
                                             uint8_t max_retries,
                                             uint8_t *out_attempts)
{
    uint8_t attempt;
    uint8_t max_attempts = (uint8_t)(1U + max_retries);

    if (t == NULL || frame == NULL || frame_len == 0U ||
        t->send_buf == NULL || t->try_read_byte == NULL || t->get_tick_ms == NULL) {
        return ARQ_STATUS_INVALID_ARG;
    }

    for (attempt = 0U; attempt < max_attempts; attempt++) {
        ARQ_AckMatcher_t matcher;
        uint32_t start_ms;

        if (t->on_attempt != NULL) {
            t->on_attempt(t->ctx, attempt);
        }
        if (t->flush_rx != NULL) {
            t->flush_rx(t->ctx);
        }

        t->send_buf(t->ctx, frame, frame_len);

        ARQ_AckMatcher_Init(&matcher);
        start_ms = t->get_tick_ms(t->ctx);

        for (;;) {
            uint8_t b = 0U;
            uint8_t got_any = 0U;

            /* 排空当前已到达的字节，避免在多字节连到时无谓延时 */
            while (t->try_read_byte(t->ctx, &b)) {
                got_any = 1U;
                if (ARQ_AckMatcher_FeedByte(&matcher, b, seq)) {
                    if (out_attempts != NULL) {
                        *out_attempts = (uint8_t)(attempt + 1U);
                    }
                    return ARQ_STATUS_OK;
                }
                /* 即使持续有杂字节，也严格检查总期限 */
                if ((uint32_t)(t->get_tick_ms(t->ctx) - start_ms) >= timeout_ms) {
                    break;
                }
            }

            if ((uint32_t)(t->get_tick_ms(t->ctx) - start_ms) >= timeout_ms) {
                break;
            }

            if (!got_any && t->yield_ms != NULL) {
                t->yield_ms(t->ctx, 1U);
            }
        }
    }

    if (out_attempts != NULL) {
        *out_attempts = max_attempts;
    }
    return ARQ_STATUS_TIMEOUT;
}

#endif /* __ARQ_PROTOCOL_H */

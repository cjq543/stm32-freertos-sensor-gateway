#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>

#include "../User/arq_protocol.h"

/* 模拟传输层环境：记录每次发送的帧、控制虚拟时钟与定时注入 ACK 字节 */
typedef struct {
    uint32_t now_ms;
    uint8_t  tx_frames[8][ARQ_DATA_FRAME_LEN];
    uint8_t  tx_count;
    uint8_t  retry_callbacks;

    /* 定时字节注入队列 */
    struct {
        uint8_t  attempt_idx; /* 在第几次发送期间注入 (0..3) */
        uint32_t delay_ms;    /* 相对该次发送起始时间的延迟 */
        uint8_t  byte;
        uint8_t  consumed;
    } rx_events[128];
    int rx_event_count;
    uint32_t attempt_start_ms;
    uint8_t  current_attempt;
} SimTransport_t;

static void sim_init(SimTransport_t *s, uint32_t start_tick_ms)
{
    memset(s, 0, sizeof(*s));
    s->now_ms = start_tick_ms;
}

static void sim_schedule_bytes(SimTransport_t *s, uint8_t attempt_idx, uint32_t delay_ms,
                               const uint8_t *data, int len, uint32_t spacing_ms)
{
    for (int i = 0; i < len; i++) {
        assert(s->rx_event_count < 128);
        s->rx_events[s->rx_event_count].attempt_idx = attempt_idx;
        s->rx_events[s->rx_event_count].delay_ms    = delay_ms + (uint32_t)i * spacing_ms;
        s->rx_events[s->rx_event_count].byte        = data[i];
        s->rx_events[s->rx_event_count].consumed    = 0;
        s->rx_event_count++;
    }
}

static void build_ack(uint8_t seq, uint8_t len, uint8_t code, uint8_t cksum_xor, uint8_t out[6])
{
    out[0] = ARQ_FRAME_HEAD_1;
    out[1] = ARQ_FRAME_HEAD_2;
    out[2] = seq;
    out[3] = len;
    out[4] = code;
    out[5] = (uint8_t)((seq + len + code) ^ cksum_xor);
}

static void sim_flush_rx(void *ctx) { (void)ctx; }

static void sim_send_buf(void *ctx, const uint8_t *buf, uint16_t len)
{
    SimTransport_t *s = (SimTransport_t *)ctx;
    assert(len == ARQ_DATA_FRAME_LEN);
    assert(s->tx_count < 8);
    memcpy(s->tx_frames[s->tx_count], buf, len);
    s->current_attempt = s->tx_count;
    s->attempt_start_ms = s->now_ms;
    s->tx_count++;
}

static int sim_try_read_byte(void *ctx, uint8_t *out_byte)
{
    SimTransport_t *s = (SimTransport_t *)ctx;
    uint32_t elapsed = (uint32_t)(s->now_ms - s->attempt_start_ms);
    for (int i = 0; i < s->rx_event_count; i++) {
        if (!s->rx_events[i].consumed &&
            s->rx_events[i].attempt_idx == s->current_attempt &&
            elapsed >= s->rx_events[i].delay_ms) {
            s->rx_events[i].consumed = 1;
            *out_byte = s->rx_events[i].byte;
            return 1;
        }
    }
    return 0;
}

static uint32_t sim_get_tick_ms(void *ctx)
{
    return ((SimTransport_t *)ctx)->now_ms;
}

static void sim_yield_ms(void *ctx, uint32_t ms)
{
    ((SimTransport_t *)ctx)->now_ms += ms;
}

static void sim_on_attempt(void *ctx, uint8_t attempt_idx)
{
    SimTransport_t *s = (SimTransport_t *)ctx;
    if (attempt_idx > 0) {
        s->retry_callbacks++;
    }
}

static ARQ_Transport_t make_transport(SimTransport_t *s)
{
    ARQ_Transport_t t;
    t.flush_rx      = sim_flush_rx;
    t.send_buf      = sim_send_buf;
    t.try_read_byte = sim_try_read_byte;
    t.get_tick_ms   = sim_get_tick_ms;
    t.yield_ms      = sim_yield_ms;
    t.on_attempt    = sim_on_attempt;
    t.ctx           = s;
    return t;
}

static void test_first_attempt_success_and_early_return(void)
{
    SimTransport_t sim;
    sim_init(&sim, 1000);
    ARQ_Transport_t t = make_transport(&sim);

    uint8_t payload[8] = {25, 50, 0x04, 0xD2, 0, 1, 72, 98};
    uint8_t frame[13];
    uint8_t ack[6];
    uint8_t attempts = 0;

    ARQ_BuildDataFrame(10, payload, frame);
    build_ack(10, 1, ARQ_ACK_CODE, 0, ack);
    sim_schedule_bytes(&sim, 0, 15, ack, 6, 0);

    ARQ_Status_t st = ARQ_SendWithRetry(&t, frame, 13, 10, ARQ_TIMEOUT_MS, ARQ_MAX_RETRIES, &attempts);
    assert(st == ARQ_STATUS_OK);
    assert(attempts == 1);
    assert(sim.tx_count == 1);
    assert(sim.retry_callbacks == 0);
    /* 收到有效 ACK 应立刻结束等待，不会耗尽 400ms */
    assert((sim.now_ms - 1000U) < 30U);
    printf("[PASS] test_first_attempt_success_and_early_return\n");
}

static void test_lost_ack_then_retry_success_same_frame(void)
{
    SimTransport_t sim;
    sim_init(&sim, 5000);
    ARQ_Transport_t t = make_transport(&sim);

    uint8_t payload[8] = {26, 48, 0x05, 0xDC, 1, 1, 80, 97};
    uint8_t frame[13];
    uint8_t ack[6];
    uint8_t attempts = 0;

    ARQ_BuildDataFrame(33, payload, frame);
    build_ack(33, 1, ARQ_ACK_CODE, 0, ack);
    /* 第 0、1、2 次丢 ACK，第 3 次（第 3 次重发，总计第 4 次发送）收到 ACK */
    sim_schedule_bytes(&sim, 3, 25, ack, 6, 0);

    ARQ_Status_t st = ARQ_SendWithRetry(&t, frame, 13, 33, ARQ_TIMEOUT_MS, ARQ_MAX_RETRIES, &attempts);
    assert(st == ARQ_STATUS_OK);
    assert(attempts == 4);
    assert(sim.tx_count == 4);
    assert(sim.retry_callbacks == 3);
    /* 每次重发必须保持完全相同的序号与负载 */
    for (int i = 0; i < 4; i++) {
        assert(memcmp(sim.tx_frames[i], frame, 13) == 0);
    }
    printf("[PASS] test_lost_ack_then_retry_success_same_frame\n");
}

static void test_all_four_attempts_fail(void)
{
    SimTransport_t sim;
    sim_init(&sim, 2000);
    ARQ_Transport_t t = make_transport(&sim);

    uint8_t payload[8] = {20, 40, 0x01, 0x02, 0, 0, 0, 0};
    uint8_t frame[13];
    uint8_t attempts = 0;

    ARQ_BuildDataFrame(7, payload, frame);
    ARQ_Status_t st = ARQ_SendWithRetry(&t, frame, 13, 7, ARQ_TIMEOUT_MS, ARQ_MAX_RETRIES, &attempts);
    assert(st == ARQ_STATUS_TIMEOUT);
    assert(attempts == 4);
    assert(sim.tx_count == 4);
    assert(sim.retry_callbacks == 3);
    assert((sim.now_ms - 2000U) == 4U * ARQ_TIMEOUT_MS);
    printf("[PASS] test_all_four_attempts_fail\n");
}

static void test_wrong_seq_bad_checksum_and_bad_len_ack_rejected(void)
{
    SimTransport_t sim;
    sim_init(&sim, 0);
    ARQ_Transport_t t = make_transport(&sim);

    uint8_t payload[8] = {25, 50, 0, 100, 0, 1, 70, 98};
    uint8_t frame[13];
    uint8_t wrong_seq[6], bad_cksum[6], bad_len[6], good_ack[6];
    uint8_t attempts = 0;

    ARQ_BuildDataFrame(99, payload, frame);
    build_ack(98, 1, ARQ_ACK_CODE, 0, wrong_seq);      /* 过期/错误序号 */
    build_ack(99, 1, ARQ_ACK_CODE, 0xFF, bad_cksum);   /* 校验和错误 */
    build_ack(99, 2, ARQ_ACK_CODE, 0, bad_len);        /* 长度错误 */
    build_ack(99, 1, ARQ_ACK_CODE, 0, good_ack);       /* 正确 ACK */

    /* attempt 0: 仅收到错误序号 ACK -> 不得成功 */
    sim_schedule_bytes(&sim, 0, 10, wrong_seq, 6, 0);
    /* attempt 1: 收到校验和错误 + 长度错误 ACK -> 不得成功 */
    sim_schedule_bytes(&sim, 1, 10, bad_cksum, 6, 0);
    sim_schedule_bytes(&sim, 1, 50, bad_len, 6, 0);
    /* attempt 2: 先收到错误序号 ACK，后收到正确 ACK -> 应在同一等待窗内成功 */
    sim_schedule_bytes(&sim, 2, 10, wrong_seq, 6, 0);
    sim_schedule_bytes(&sim, 2, 40, good_ack, 6, 0);

    ARQ_Status_t st = ARQ_SendWithRetry(&t, frame, 13, 99, ARQ_TIMEOUT_MS, ARQ_MAX_RETRIES, &attempts);
    assert(st == ARQ_STATUS_OK);
    assert(attempts == 3);
    assert(sim.tx_count == 3);
    printf("[PASS] test_wrong_seq_bad_checksum_and_bad_len_ack_rejected\n");
}

static void test_total_deadline_with_byte_trickle_and_tick_wraparound(void)
{
    SimTransport_t sim;
    /* 从接近 uint32_t 溢出边界开始，验证回绕安全 */
    uint32_t start = 0xFFFFFF00U;
    sim_init(&sim, start);
    ARQ_Transport_t t = make_transport(&sim);

    uint8_t payload[8] = {25, 50, 0, 100, 0, 1, 70, 98};
    uint8_t frame[13];
    uint8_t noise[10] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA};
    uint8_t attempts = 0;

    ARQ_BuildDataFrame(0, payload, frame);
    /* 每 50ms 滴灌 1 个杂字节，旧的“空闲超时”会被无限延长；新总期限必须在 400ms 准时超时 */
    for (uint8_t a = 0; a < 4; a++) {
        sim_schedule_bytes(&sim, a, 20, noise, 10, 50);
    }

    ARQ_Status_t st = ARQ_SendWithRetry(&t, frame, 13, 0, ARQ_TIMEOUT_MS, ARQ_MAX_RETRIES, &attempts);
    assert(st == ARQ_STATUS_TIMEOUT);
    assert(attempts == 4);
    assert((uint32_t)(sim.now_ms - start) == 4U * ARQ_TIMEOUT_MS);
    printf("[PASS] test_total_deadline_with_byte_trickle_and_tick_wraparound\n");
}

int main(void)
{
    test_first_attempt_success_and_early_return();
    test_lost_ack_then_retry_success_same_frame();
    test_all_four_attempts_fail();
    test_wrong_seq_bad_checksum_and_bad_len_ack_rejected();
    test_total_deadline_with_byte_trickle_and_tick_wraparound();
    printf("ALL ARQ OFFLINE TESTS PASSED!\n");
    return 0;
}

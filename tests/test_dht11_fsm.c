#include <stdio.h>
#include <stdint.h>
#include <assert.h>

#ifndef DHT11_UNIT_TEST
#define DHT11_UNIT_TEST
#endif
#include "../Hardware/DHT11.h"

/* 按 DHT11 协议波形向 FSM 注入完整的 5 字节（40 bit）边沿与定时事件 */
static uint16_t feed_valid_dht11_waveform(uint16_t t_us, const uint8_t raw[5])
{
    /* 1. 18.5ms 起始低电平到期 -> 释放总线并进入 WAIT_RESP_LOW */
    t_us = (uint16_t)(t_us + 18500U);
    DHT11_Test_OnTimerEvent(t_us);
    assert(DHT11_Test_GetState() == DHT11_STATE_WAIT_RESP_LOW);
    assert(DHT11_Test_IsExtiEnabled() == 1U);
    assert(DHT11_Test_IsBusDrivenLow() == 0U);

    /* 2. 30us 后传感器拉低 80us */
    t_us = (uint16_t)(t_us + 30U);
    DHT11_Test_OnEdgeEvent(0U, t_us);
    assert(DHT11_Test_GetState() == DHT11_STATE_WAIT_RESP_HIGH);

    /* 3. 80us 后传感器拉高 80us */
    t_us = (uint16_t)(t_us + 80U);
    DHT11_Test_OnEdgeEvent(1U, t_us);
    assert(DHT11_Test_GetState() == DHT11_STATE_WAIT_RESP_END);

    /* 4. 80us 后传感器拉低进入第 0 位 */
    t_us = (uint16_t)(t_us + 80U);
    DHT11_Test_OnEdgeEvent(0U, t_us);
    assert(DHT11_Test_GetState() == DHT11_STATE_READ_BIT_LOW);

    /* 5. 逐位发送 40 bit（高位在前）：50us 低 + (27us=0 / 70us=1) 高 */
    for (int bit = 0; bit < 40; bit++) {
        uint8_t byte_val = raw[bit >> 3];
        uint8_t bit_val  = (uint8_t)((byte_val >> (7 - (bit & 7))) & 1U);

        t_us = (uint16_t)(t_us + 50U);
        DHT11_Test_OnEdgeEvent(1U, t_us);
        assert(DHT11_Test_GetState() == DHT11_STATE_READ_BIT_HIGH);

        t_us = (uint16_t)(t_us + (bit_val ? 70U : 27U));
        DHT11_Test_OnEdgeEvent(0U, t_us);
    }

    assert(DHT11_Test_GetState() == DHT11_STATE_IDLE);
    assert(DHT11_Test_IsExtiEnabled() == 0U);
    return t_us;
}

static void test_normal_async_capture_and_timer_wrap(void)
{
    uint8_t temp = 0, humi = 0;
    DHT11_Stats_t st;

    DHT11_Init();
    assert(DHT11_Test_GetState() == DHT11_STATE_IDLE);
    assert(DHT11_GetResult(&temp, &humi) == 0U);
    assert(DHT11_Read_Data(&temp, &humi) == DHT11_ERR_BUSY);

    /* 触发采集：调用必须立即返回并进入 START_LOW */
    DHT11_FSM_Poll(100);
    assert(DHT11_Test_GetState() == DHT11_STATE_START_LOW);
    assert(DHT11_Test_IsBusDrivenLow() == 1U);
    assert(DHT11_Test_GetArmedTimeoutUs() == 18500U);

    /* 喂入合法波形：湿度=52%, 温度=24C */
    uint8_t raw1[5] = {52, 0, 24, 0, (uint8_t)(52 + 0 + 24 + 0)};
    feed_valid_dht11_waveform(0, raw1);

    assert(DHT11_GetResult(&temp, &humi) == 1U);
    assert(temp == 24 && humi == 52);
    assert(DHT11_Read_Data(&temp, &humi) == DHT11_OK);
    assert(DHT11_GetLastErr() == DHT11_OK);

    /* 未满 1500ms 周期不会重复触发 */
    DHT11_FSM_Poll(1000);
    assert(DHT11_Test_GetState() == DHT11_STATE_IDLE);

    /* 满 1500ms 后自动触发第二次采集，并在 16-bit TIM2 溢出边界附近完成 */
    DHT11_FSM_Poll(1600);
    assert(DHT11_Test_GetState() == DHT11_STATE_START_LOW);
    uint8_t raw2[5] = {61, 0, 28, 0, (uint8_t)(61 + 0 + 28 + 0)};
    feed_valid_dht11_waveform(60000U, raw2);

    assert(DHT11_GetResult(&temp, &humi) == 1U);
    assert(temp == 28 && humi == 61);
    DHT11_GetStats(&st);
    assert(st.sample_attempts == 2 && st.success_count == 2);
    printf("[PASS] test_normal_async_capture_and_timer_wrap\n");
}

static void test_timeout_no_response_and_recovery(void)
{
    uint8_t temp = 0, humi = 0;
    DHT11_Stats_t st;

    DHT11_Init();
    DHT11_FSM_Poll(50);
    assert(DHT11_Test_GetState() == DHT11_STATE_START_LOW);

    /* 18.5ms 到期释放总线 -> WAIT_RESP_LOW */
    DHT11_Test_OnTimerEvent(18500U);
    assert(DHT11_Test_GetState() == DHT11_STATE_WAIT_RESP_LOW);

    /* 传感器断开无响应：200us 超时触发 */
    DHT11_Test_OnTimerEvent(18700U);
    assert(DHT11_Test_GetState() == DHT11_STATE_IDLE);
    assert(DHT11_Test_IsExtiEnabled() == 0U);
    assert(DHT11_GetLastErr() == DHT11_ERR_NO_RESP);

    /* 下一个周期自动重新采集并恢复成功 */
    DHT11_FSM_Poll(1600);
    assert(DHT11_Test_GetState() == DHT11_STATE_START_LOW);
    uint8_t raw[5] = {45, 0, 23, 0, 68};
    feed_valid_dht11_waveform(0, raw);

    assert(DHT11_GetResult(&temp, &humi) == 1U);
    assert(temp == 23 && humi == 45);
    assert(DHT11_GetLastErr() == DHT11_OK);
    DHT11_GetStats(&st);
    assert(st.timeout_err_count == 1 && st.success_count == 1);
    printf("[PASS] test_timeout_no_response_and_recovery\n");
}

static void test_missing_edge_and_checksum_error_recovery(void)
{
    uint8_t temp = 0, humi = 0;
    DHT11_Stats_t st;

    DHT11_Init();
    /* 先成功一次建立有效快照 */
    DHT11_FSM_Poll(100);
    uint8_t good[5] = {50, 0, 25, 0, 75};
    feed_valid_dht11_waveform(0, good);
    assert(DHT11_GetResult(&temp, &humi) == 1U && temp == 25 && humi == 50);

    /* 第二次：校验和错误 -> 不破坏已有快照并回到 IDLE */
    DHT11_FSM_Poll(1600);
    uint8_t bad_cksum[5] = {50, 0, 99, 0, 75};
    feed_valid_dht11_waveform(0, bad_cksum);
    assert(DHT11_GetLastErr() == DHT11_ERR_CHECKSUM);
    assert(DHT11_GetResult(&temp, &humi) == 1U && temp == 25 && humi == 50);

    /* 第三次：中途缺边沿超时 -> 释放资源回到 IDLE */
    DHT11_FSM_Poll(3100);
    uint16_t t = 18500U;
    DHT11_Test_OnTimerEvent(t);          /* -> WAIT_RESP_LOW */
    t += 30;  DHT11_Test_OnEdgeEvent(0, t); /* -> WAIT_RESP_HIGH */
    t += 80;  DHT11_Test_OnEdgeEvent(1, t); /* -> WAIT_RESP_END */
    t += 80;  DHT11_Test_OnEdgeEvent(0, t); /* -> READ_BIT_LOW */
    t += 150; DHT11_Test_OnTimerEvent(t);   /* 位超时 */
    assert(DHT11_Test_GetState() == DHT11_STATE_IDLE);
    assert(DHT11_GetLastErr() == DHT11_ERR_BIT_TIMEOUT);

    /* 第四次：自动恢复正常采集 */
    DHT11_FSM_Poll(4600);
    uint8_t good2[5] = {55, 0, 26, 0, 81};
    feed_valid_dht11_waveform(0, good2);
    assert(DHT11_GetResult(&temp, &humi) == 1U && temp == 26 && humi == 55);

    DHT11_GetStats(&st);
    assert(st.success_count == 2 && st.checksum_err_count == 1 && st.timeout_err_count == 1);
    printf("[PASS] test_missing_edge_and_checksum_error_recovery\n");
}

int main(void)
{
    test_normal_async_capture_and_timer_wrap();
    test_timeout_no_response_and_recovery();
    test_missing_edge_and_checksum_error_recovery();
    printf("ALL DHT11 FSM OFFLINE TESTS PASSED!\n");
    return 0;
}

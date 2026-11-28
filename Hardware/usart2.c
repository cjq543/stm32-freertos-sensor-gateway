#include "usart2.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "Delay.h"
#include "FreeRTOS.h"
#include "task.h"

// 初始化 USART2 (PA2 -> TX2, PA3 -> RX2)
void USART2_Init(uint32_t bound) {
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // PA2 TX 推挽复用
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA3 RX 浮空输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

void USART2_SendByte(uint8_t Byte) {
    USART_SendData(USART2, Byte);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
}

void USART2_SendString(char *str) {
    while (*str) {
        while (!(USART2->SR & USART_SR_TXE));
        USART2->DR = (*str++ & 0xFF);
    }
    while (!(USART2->SR & USART_SR_TC));
}

void USART2_SendBuf(const uint8_t *buf, uint16_t len) {
    uint16_t i;
    for (i = 0; i < len; i++) {
        while (!(USART2->SR & USART_SR_TXE));
        USART2->DR = (buf[i] & 0xFF);
    }
    while (!(USART2->SR & USART_SR_TC));
}

/* 清溢出/噪声/帧错误 + 读空 RX。STM32 若 ORE 置位，后续收包会丢字节 */
static void USART2_ClearErrors(void)
{
    volatile uint32_t sr, dr;
    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET ||
        USART_GetFlagStatus(USART2, USART_FLAG_NE) != RESET ||
        USART_GetFlagStatus(USART2, USART_FLAG_FE) != RESET) {
        sr = USART2->SR;
        dr = USART2->DR;
        (void)sr;
        (void)dr;
    }
}

void USART2_FlushRx(void)
{
    volatile uint32_t guard = 0;
    USART2_ClearErrors();
    while (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET) {
        (void)USART_ReceiveData(USART2);
        if (++guard > 4096) {
            break;
        }
    }
}

int USART2_TryReadByte(uint8_t *out_byte)
{
    USART2_ClearErrors();
    if (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET) {
        uint8_t b = (uint8_t)(USART2->DR & 0xFF);
        if (out_byte != 0) {
            *out_byte = b;
        }
        return 1;
    }
    return 0;
}

/* 获取当前时间或推进总期限计数（支持调度器启动前后的无符号回绕安全判断） */
static uint8_t usart2_scheduler_running(void)
{
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ? 1U : 0U;
}

/* 收字符串：以 \0 结尾，带总期限 timeout_ms（并保留短空闲提前返回以便 AT 指令快速结束） */
int USART2_ReceiveString(char *buf, int max_len, uint32_t timeout_ms)
{
    int i = 0;
    uint32_t idle_us = 0;
    const uint32_t inter_byte_idle_us = 80000U; /* 收到数据后 80ms 无新字节即提前返回 */

    if (buf == 0 || max_len <= 0) {
        return 0;
    }

    USART2_ClearErrors();

    if (usart2_scheduler_running()) {
        TickType_t start_tick = xTaskGetTickCount();
        TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
        uint32_t last_rx_tick = (uint32_t)start_tick;

        while ((TickType_t)(xTaskGetTickCount() - start_tick) < timeout_ticks && i < max_len - 1) {
            uint8_t b = 0;
            if (USART2_TryReadByte(&b)) {
                buf[i++] = (char)b;
                last_rx_tick = (uint32_t)xTaskGetTickCount();
            } else {
                if (i > 0 && (uint32_t)(xTaskGetTickCount() - last_rx_tick) >= pdMS_TO_TICKS(80)) {
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(1));
            }
        }
    } else {
        uint32_t elapsed_us = 0;
        uint32_t total_us = timeout_ms * 1000U;
        while (elapsed_us < total_us && i < max_len - 1) {
            uint8_t b = 0;
            if (USART2_TryReadByte(&b)) {
                buf[i++] = (char)b;
                idle_us = 0;
            } else {
                if (i > 0 && idle_us >= inter_byte_idle_us) {
                    break;
                }
                Delay_us(10);
                elapsed_us += 10U;
                idle_us += 10U;
            }
        }
    }

    buf[i] = '\0';
    return i;
}

/* 接收原始二进制字节：严格按总期限 timeout_ms 计时，逐字节到达不重置总期限 */
int USART2_ReceiveBuf(uint8_t *buf, int max_len, uint32_t timeout_ms)
{
    int i = 0;

    if (buf == 0 || max_len <= 0) {
        return 0;
    }

    USART2_ClearErrors();

    if (usart2_scheduler_running()) {
        TickType_t start_tick = xTaskGetTickCount();
        TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

        while ((TickType_t)(xTaskGetTickCount() - start_tick) < timeout_ticks && i < max_len) {
            uint8_t b = 0;
            if (USART2_TryReadByte(&b)) {
                buf[i++] = b;
            } else {
                vTaskDelay(pdMS_TO_TICKS(1));
            }
        }
    } else {
        uint32_t elapsed_us = 0;
        uint32_t total_us = timeout_ms * 1000U;

        while (elapsed_us < total_us && i < max_len) {
            uint8_t b = 0;
            if (USART2_TryReadByte(&b)) {
                buf[i++] = b;
            } else {
                Delay_us(10);
                elapsed_us += 10U;
            }
        }
    }

    return i;
}

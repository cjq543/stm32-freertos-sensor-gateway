#include "usart2.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "Delay.h"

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

/* 收字符串：以 \0 结尾 */
int USART2_ReceiveString(char *buf, int max_len, uint32_t timeout_ms)
{
    int i = 0;
    uint32_t idle_us = 0;
    uint32_t max_idle_us = timeout_ms * 1000U;

    if (buf == 0 || max_len <= 0) {
        return 0;
    }

    USART2_ClearErrors();

    while (idle_us < max_idle_us && i < max_len - 1) {
        if (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET) {
            buf[i++] = (char)(USART2->DR & 0xFF);
            idle_us = 0;
        } else {
            Delay_us(10);
            idle_us += 10;
        }
    }
    buf[i] = '\0';
    return i;
}

/* 接收原始二进制字节 */
int USART2_ReceiveBuf(uint8_t *buf, int max_len, uint32_t timeout_ms)
{
    int i = 0;
    uint32_t idle_us = 0;
    uint32_t max_idle_us = timeout_ms * 1000U;

    if (buf == 0 || max_len <= 0) {
        return 0;
    }

    USART2_ClearErrors();

    while (idle_us < max_idle_us && i < max_len) {
        if (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET) {
            buf[i++] = (uint8_t)(USART2->DR & 0xFF);
            idle_us = 0;
        } else {
            Delay_us(10);
            idle_us += 10;
        }
    }
    return i;
}

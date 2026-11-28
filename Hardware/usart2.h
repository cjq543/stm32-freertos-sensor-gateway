#ifndef __USART2_H
#define __USART2_H

#include "stm32f10x.h"
#include <stdint.h>

void USART2_Init(uint32_t bound);
void USART2_SendByte(uint8_t Byte);
void USART2_SendString(char *String);
void USART2_SendBuf(const uint8_t *buf, uint16_t len);

/* 带超时的接收：最多等 timeout_ms，收满或超时返回；返回实际字节数 */
int  USART2_ReceiveString(char *buf, int max_len, uint32_t timeout_ms);
int  USART2_ReceiveBuf(uint8_t *buf, int max_len, uint32_t timeout_ms);
void USART2_FlushRx(void);

#endif

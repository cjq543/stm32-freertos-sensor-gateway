#ifndef __USART2_H
#define __USART2_H

#include "stm32f10x.h"
#include <stdint.h>

void USART2_Init(uint32_t bound);
void USART2_SendByte(uint8_t Byte);
void USART2_SendString(char *String);
void USART2_SendBuf(const uint8_t *buf, uint16_t len);

/* 非阻塞尝试读取 1 字节：有数据返回 1 并写入 *out_byte，否则返回 0 */
int  USART2_TryReadByte(uint8_t *out_byte);

/* 带总期限超时的接收：在 timeout_ms 总期限内收满或超时返回，不会被逐字节到达无限延长 */
int  USART2_ReceiveString(char *buf, int max_len, uint32_t timeout_ms);
int  USART2_ReceiveBuf(uint8_t *buf, int max_len, uint32_t timeout_ms);
void USART2_FlushRx(void);

#endif

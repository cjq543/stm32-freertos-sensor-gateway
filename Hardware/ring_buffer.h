#ifndef __RING_BUFFER_H
#define __RING_BUFFER_H

#include <stdint.h>

#define PPG_BUF_SIZE 256 // 2的8次方，必须与 0xFF 掩码对齐

typedef struct {
    uint32_t red[PPG_BUF_SIZE];
    uint32_t ir[PPG_BUF_SIZE];
    volatile uint16_t head;       // 写指针（采集/ISR中自增）
    volatile uint16_t tail;       // 读指针（算法任务中自增）
    volatile uint32_t drop_count; // 溢出丢弃计数
} PPGRingBuf_t;

void PPG_Buf_Init(void);
void PPG_Buf_Put(uint32_t red_val, uint32_t ir_val);
uint8_t PPG_Buf_Get(uint32_t *red_val, uint32_t *ir_val);
uint16_t PPG_Buf_GetCount(void);
uint32_t PPG_Buf_GetDropCount(void);

#endif /* __RING_BUFFER_H */

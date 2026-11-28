#include "ring_buffer.h"
#include <string.h>

static PPGRingBuf_t ppg_buf;

void PPG_Buf_Init(void)
{
    memset((void *)&ppg_buf, 0, sizeof(PPGRingBuf_t));
}

void PPG_Buf_Put(uint32_t red_val, uint32_t ir_val)
{
    uint16_t next_head = (ppg_buf.head + 1) & (PPG_BUF_SIZE - 1);
    if (next_head == ppg_buf.tail) {
        ppg_buf.drop_count++; // 溢出保护：不覆盖旧数据，记录丢弃异常
        return;
    }
    ppg_buf.red[ppg_buf.head] = red_val;
    ppg_buf.ir[ppg_buf.head]  = ir_val;
    ppg_buf.head = next_head;
}

uint8_t PPG_Buf_Get(uint32_t *red_val, uint32_t *ir_val)
{
    if (ppg_buf.head == ppg_buf.tail) {
        return 0; // 缓冲区空
    }
    if (red_val != 0) {
        *red_val = ppg_buf.red[ppg_buf.tail];
    }
    if (ir_val != 0) {
        *ir_val  = ppg_buf.ir[ppg_buf.tail];
    }
    ppg_buf.tail = (ppg_buf.tail + 1) & (PPG_BUF_SIZE - 1);
    return 1;
}

uint16_t PPG_Buf_GetCount(void)
{
    return (ppg_buf.head - ppg_buf.tail) & (PPG_BUF_SIZE - 1);
}

uint32_t PPG_Buf_GetDropCount(void)
{
    return ppg_buf.drop_count;
}

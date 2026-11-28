#ifndef __MAX30102_H
#define __MAX30102_H

#include "stm32f10x.h"
#include <stdint.h>

/* I2C 引脚定义: SCL -> PB6, SDA -> PB7 */
#define MAX30102_I2C_PORT       GPIOB
#define MAX30102_I2C_RCC        RCC_APB2Periph_GPIOB
#define MAX30102_SCL_PIN        GPIO_Pin_6
#define MAX30102_SDA_PIN        GPIO_Pin_7

/* 7位地址 0x57, 写0xAE, 读0xAF */
#define MAX30102_ADDR_WRITE     0xAE
#define MAX30102_ADDR_READ      0xAF

/* 核心寄存器 */
#define REG_INTR_STATUS_1       0x00
#define REG_INTR_STATUS_2       0x01
#define REG_INTR_ENABLE_1       0x02
#define REG_INTR_ENABLE_2       0x03
#define REG_FIFO_WR_PTR         0x04
#define REG_OVF_COUNTER         0x05
#define REG_FIFO_RD_PTR         0x06
#define REG_FIFO_DATA           0x07
#define REG_FIFO_CONFIG         0x08
#define REG_MODE_CONFIG         0x09
#define REG_SPO2_CONFIG         0x0A
#define REG_LED1_PA             0x0C // Red LED
#define REG_LED2_PA             0x0D // IR LED
#define REG_PILOT_PA            0x10
#define REG_MULTI_LED_CTRL1     0x11
#define REG_MULTI_LED_CTRL2     0x12
#define REG_PART_ID             0xFF // 应为 0x15

/* MAX30102 有效采样率与 FIFO 诊断统计 */
typedef struct {
    uint32_t valid_samples;     /* 实际从非空硬件 FIFO 读出的有效样本数 */
    uint32_t fifo_overflows;    /* 硬件 OVF_COUNTER 累计溢出丢样本数 */
    uint32_t empty_polls;       /* 轮询时 FIFO 为空的次数（未误当新样本） */
    uint32_t i2c_errors;        /* I2C NACK/读写错误次数 */
    uint8_t  last_fifo_avail;   /* 最近一次轮询观察到的硬件 FIFO 积压深度 */
} MAX30102_Stats_t;

/* 函数声明 */
uint8_t MAX30102_Init(void);
uint8_t MAX30102_ReadPartID(void);
void    MAX30102_Reset(void);
uint8_t MAX30102_ReadFIFO(uint32_t *red, uint32_t *ir);
uint8_t MAX30102_ReadFIFOBurst(uint32_t *red_buf, uint32_t *ir_buf, uint8_t max_samples, uint8_t *samples_read);
void    MAX30102_GetStats(MAX30102_Stats_t *stats);
void    MAX30102_ResetStats(void);

#endif /* __MAX30102_H */

#ifndef __DHT11_H
#define __DHT11_H

#ifndef DHT11_UNIT_TEST
#include "stm32f10x.h"
#endif
#include <stdint.h>

/* DHT11 非阻塞异步状态机状态 */
typedef enum {
    DHT11_STATE_IDLE = 0,          /* 空闲，等待下一次定时触发 */
    DHT11_STATE_START_LOW,         /* 主机拉低 >=18ms 起始信号（TIM2 CC1 定时结束） */
    DHT11_STATE_WAIT_RESP_LOW,     /* 主机释放总线，等待传感器 80us 低电平响应（下降沿） */
    DHT11_STATE_WAIT_RESP_HIGH,    /* 收到低响应，等待传感器 80us 高电平响应（上升沿） */
    DHT11_STATE_WAIT_RESP_END,     /* 收到高响应，等待首个数据位起始低电平（下降沿） */
    DHT11_STATE_READ_BIT_LOW,      /* 等待数据位 50us 低电平结束（上升沿） */
    DHT11_STATE_READ_BIT_HIGH,     /* 等待数据位高电平结束并测量脉宽（下降沿） */
    DHT11_STATE_CHECKSUM,          /* 40 bit 接收完成，校验并发布快照 */
    DHT11_STATE_ERROR              /* 异常清理态，释放总线与中断后回到 IDLE */
} DHT11_State_t;

/* 错误码定义 */
typedef enum {
    DHT11_OK = 0,                  /* 采集成功 */
    DHT11_ERR_NO_RESP = 1,         /* 无响应（未检测到传感器拉低） */
    DHT11_ERR_RESP_LOW_TO = 2,     /* 传感器 80us 响应低电平超时或脉宽异常 */
    DHT11_ERR_RESP_HIGH_TO = 3,    /* 传感器 80us 响应高电平超时或脉宽异常 */
    DHT11_ERR_CHECKSUM = 4,        /* 40 bit 校验和错误 */
    DHT11_ERR_BIT_TIMEOUT = 5,     /* 数据位边沿缺失/超时 */
    DHT11_ERR_BAD_PULSE = 6,       /* 数据位脉宽超出协议范围 */
    DHT11_ERR_BUSY = 7             /* 正在异步采集中，尚无有效历史数据 */
} DHT11_Err_t;

/* 诊断统计结构 */
typedef struct {
    uint32_t sample_attempts;      /* 总触发次数 */
    uint32_t success_count;        /* 成功次数 */
    uint32_t checksum_err_count;   /* 校验错误次数 */
    uint32_t timeout_err_count;    /* 超时/缺边沿次数 */
    uint8_t  last_err;             /* 最近一次错误码 (DHT11_Err_t) */
    uint8_t  state;                /* 当前 FSM 状态 (DHT11_State_t) */
} DHT11_Stats_t;

void    DHT11_Init(void);
void    DHT11_FSM_Poll(uint32_t current_tick_ms);
uint8_t DHT11_GetResult(uint8_t *temp, uint8_t *humi);

/* 非阻塞接口：仅读取最新一致快照，不再阻塞任务调度；返回 DHT11_OK(0) 或错误码 */
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi);
uint8_t DHT11_GetLastErr(void);
void    DHT11_GetStats(DHT11_Stats_t *stats);

/* 硬件中断入口（由 stm32f10x_it.c 调用，不调用任何 FreeRTOS API） */
void    DHT11_TIM2_IRQHandler(void);
void    DHT11_EXTI0_IRQHandler(void);

#ifdef DHT11_UNIT_TEST
/* 离线仿真测试钩子：直接注入定时事件与引脚边沿事件 */
void    DHT11_Test_OnTimerEvent(uint16_t now_us);
void    DHT11_Test_OnEdgeEvent(uint8_t pin_level, uint16_t now_us);
uint16_t DHT11_Test_GetArmedTimeoutUs(void);
uint8_t DHT11_Test_IsExtiEnabled(void);
uint8_t DHT11_Test_IsBusDrivenLow(void);
DHT11_State_t DHT11_Test_GetState(void);
#endif

#endif /* __DHT11_H */

#include "stm32f10x.h"
#include "Delay.h"
#include "FreeRTOS.h"
#include "task.h"

static uint8_t tim4_inited = 0;

static void TIM4_Init(void)
{
    if (!tim4_inited) {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
        TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
        TIM_TimeBaseStructure.TIM_Period = 0xFFFF;
        TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1; // 72MHz / 72 = 1MHz (精确 1us 计数一次)
        TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
        TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
        TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
        TIM_Cmd(TIM4, ENABLE);
        tim4_inited = 1;
    }
}

/**
  * @brief  微秒级精准延时（基于硬件定时器 TIM4，1MHz 时基，分毫不差）
  * @param  xus 延时微秒数
  */
void Delay_us(uint32_t xus)
{
    TIM4_Init();
    while (xus > 50000) {
        uint16_t t0 = TIM4->CNT;
        while ((uint16_t)(TIM4->CNT - t0) < 50000);
        xus -= 50000;
    }
    uint16_t t0 = TIM4->CNT;
    while ((uint16_t)(TIM4->CNT - t0) < (uint16_t)xus);
}

/**
  * @brief  毫秒级延时：FreeRTOS 调度器运行中则让出 CPU，否则硬件微秒累加
  * @param  xms 延时毫秒数
  */
void Delay_ms(uint32_t xms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        vTaskDelay(pdMS_TO_TICKS(xms));
    } else {
        while (xms--) {
            Delay_us(1000);
        }
    }
}

/**
  * @brief  秒级延时
  * @param  xs 延时秒数
  */
void Delay_s(uint32_t xs)
{
    while (xs--) {
        Delay_ms(1000);
    }
}

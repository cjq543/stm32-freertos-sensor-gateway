#include "DHT11.h"

/*
 * DHT11 真异步非阻塞有限状态机（TIM2 微秒定时/比较中断 + PA0 EXTI0 双边沿中断）
 *
 * 硬件资源分配：
 *   - 数据线：PA0（与原接线一致）
 *   - 定时器：TIM2（APB1 72MHz / 72 = 1MHz，1us 分辨率，独立于 Delay.c 的 TIM4）
 *   - 外部中断：EXTI_Line0（映射到 PA0，上升/下降双边沿触发）
 *   - NVIC 优先级：Group 4 下 TIM2_IRQn 与 EXTI0_IRQn 均设为 PreemptionPriority = 6
 *     （>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5），两者同抢占级互不嵌套，
 *     且中断服务函数内不调用任何 FreeRTOS API，仅维护状态、时间戳、位数据与快照。
 */

#define DHT11_SAMPLE_PERIOD_MS      1500U   /* 采集周期：1.5s */
#define DHT11_WATCHDOG_TIMEOUT_MS   100U    /* 任务侧兜底超时（单次完整采集约 24ms） */

/* 协议时序参数（单位：us） */
#define DHT11_START_LOW_US          18500U  /* 主机拉低起始信号 >= 18ms */
#define DHT11_WAIT_RESP_LOW_TO_US   200U    /* 释放总线后等待传感器拉低超时 */
#define DHT11_WAIT_RESP_HIGH_TO_US  200U    /* 传感器 80us 低响应超时 */
#define DHT11_WAIT_RESP_END_TO_US   200U    /* 传感器 80us 高响应超时 */
#define DHT11_BIT_LOW_TO_US         150U    /* 数据位 50us 低电平超时 */
#define DHT11_BIT_HIGH_TO_US        150U    /* 数据位高电平（26~70us）超时 */

/* 脉宽合法范围与 0/1 判决阈值（单位：us） */
#define DHT11_RESP_PULSE_MIN_US     35U
#define DHT11_RESP_PULSE_MAX_US     140U
#define DHT11_BIT_LOW_MIN_US        20U
#define DHT11_BIT_LOW_MAX_US        120U
#define DHT11_BIT_HIGH_MIN_US       10U
#define DHT11_BIT_HIGH_MAX_US       120U
#define DHT11_BIT_ONE_THRESHOLD_US  48U     /* 26~28us 判为 0，70us 判为 1 */

#ifndef DHT11_UNIT_TEST
#define DHT11_PORT                  GPIOA
#define DHT11_PIN                   GPIO_Pin_0
#define DHT11_RCC                   RCC_APB2Periph_GPIOA
#define DHT11_NVIC_PRIO             6U      /* >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5) */
#define DHT11_DMB()                 __DMB()
#else
#define DHT11_DMB()                 ((void)0)
#endif

typedef struct {
    /* 任务与中断共享的 Seqlock 快照字段 */
    volatile uint32_t snapshot_seq;
    volatile uint8_t  temperature;
    volatile uint8_t  humidity;
    volatile uint8_t  is_valid;

    /* FSM 运行态字段（由 TIM2/EXTI0 ISR 推进，IDLE 时由轮询触发） */
    volatile DHT11_State_t state;
    volatile uint8_t  last_err;
    volatile uint8_t  bit_index;
    volatile uint8_t  raw[5];
    volatile uint16_t edge_ts_us;

    /* 周期调度与统计 */
    uint32_t last_trigger_ms;
    uint8_t  has_triggered;
    volatile uint32_t sample_attempts;
    volatile uint32_t success_count;
    volatile uint32_t checksum_err_count;
    volatile uint32_t timeout_err_count;
} DHT11_Ctrl_t;

static DHT11_Ctrl_t s_dht11;

/* ============================================================================
 * 底层硬件抽象（目标板走寄存器/StdPeriph，离线单测走仿真桩）
 * ============================================================================ */
#ifndef DHT11_UNIT_TEST

static void dht11_hw_gpio_out_low(void)
{
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = DHT11_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gpio);
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
}

static void dht11_hw_gpio_out_high(void)
{
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = DHT11_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gpio);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
}

static void dht11_hw_gpio_input_pullup(void)
{
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin  = DHT11_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(DHT11_PORT, &gpio);
}

static uint16_t dht11_hw_get_us(void)
{
    return TIM2->CNT;
}

static void dht11_hw_arm_timer_us(uint16_t now_us, uint16_t delay_us)
{
    TIM2->CCR1 = (uint16_t)(now_us + delay_us);
    TIM2->SR   = (uint16_t)~TIM_IT_CC1;
    TIM2->DIER |= TIM_IT_CC1;
}

static void dht11_hw_stop_timer(void)
{
    TIM2->DIER &= (uint16_t)~TIM_IT_CC1;
    TIM2->SR    = (uint16_t)~TIM_IT_CC1;
}

static void dht11_hw_enable_exti(void)
{
    EXTI->PR   = EXTI_Line0;
    EXTI->IMR |= EXTI_Line0;
}

static void dht11_hw_disable_exti(void)
{
    EXTI->IMR &= ~EXTI_Line0;
    EXTI->PR   = EXTI_Line0;
}

static void dht11_hw_init_peripherals(void)
{
    TIM_TimeBaseInitTypeDef tim;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(DHT11_RCC | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    dht11_hw_gpio_out_high();

    /* TIM2: 72MHz / 72 = 1MHz (1us/tick)，自由运行 16-bit 计数器 */
    TIM_DeInit(TIM2);
    tim.TIM_Prescaler     = 72 - 1;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_Period        = 0xFFFF;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update | TIM_FLAG_CC1);
    TIM_ITConfig(TIM2, TIM_IT_CC1, DISABLE);
    TIM_Cmd(TIM2, ENABLE);

    /* EXTI0 映射到 PA0，上升/下降双边沿触发，默认屏蔽 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    exti.EXTI_Line    = EXTI_Line0;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);
    dht11_hw_disable_exti();

    /* NVIC 配置：两者同抢占优先级 6 (>= 5)，互不嵌套且不调用 FreeRTOS API */
    nvic.NVIC_IRQChannel                   = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = DHT11_NVIC_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = EXTI0_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = DHT11_NVIC_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

#else /* DHT11_UNIT_TEST */

static uint16_t s_sim_now_us = 0;
static uint16_t s_sim_armed_delay_us = 0;
static uint8_t  s_sim_timer_enabled = 0;
static uint8_t  s_sim_exti_enabled = 0;
static uint8_t  s_sim_bus_low = 0;

static void dht11_hw_gpio_out_low(void)      { s_sim_bus_low = 1; }
static void dht11_hw_gpio_out_high(void)     { s_sim_bus_low = 0; }
static void dht11_hw_gpio_input_pullup(void) { s_sim_bus_low = 0; }
static uint16_t dht11_hw_get_us(void)        { return s_sim_now_us; }
static void dht11_hw_arm_timer_us(uint16_t now_us, uint16_t delay_us)
{
    (void)now_us;
    s_sim_armed_delay_us = delay_us;
    s_sim_timer_enabled = 1;
}
static void dht11_hw_stop_timer(void)        { s_sim_timer_enabled = 0; s_sim_armed_delay_us = 0; }
static void dht11_hw_enable_exti(void)       { s_sim_exti_enabled = 1; }
static void dht11_hw_disable_exti(void)      { s_sim_exti_enabled = 0; }
static void dht11_hw_init_peripherals(void)
{
    s_sim_now_us = 0;
    s_sim_armed_delay_us = 0;
    s_sim_timer_enabled = 0;
    s_sim_exti_enabled = 0;
    s_sim_bus_low = 0;
}

#endif /* DHT11_UNIT_TEST */

/* ============================================================================
 * 状态机核心迁移函数
 * ============================================================================ */

static void dht11_abort_to_idle(uint8_t err_code, uint8_t is_timeout)
{
    s_dht11.state = DHT11_STATE_ERROR;
    dht11_hw_disable_exti();
    dht11_hw_stop_timer();
    dht11_hw_gpio_out_high();

    s_dht11.last_err = err_code;
    if (is_timeout) {
        s_dht11.timeout_err_count++;
    } else if (err_code == DHT11_ERR_CHECKSUM) {
        s_dht11.checksum_err_count++;
    }
    s_dht11.state = DHT11_STATE_IDLE;
}

static void dht11_finish_and_verify(void)
{
    uint8_t sum;

    s_dht11.state = DHT11_STATE_CHECKSUM;
    dht11_hw_disable_exti();
    dht11_hw_stop_timer();
    dht11_hw_gpio_out_high();

    sum = (uint8_t)(s_dht11.raw[0] + s_dht11.raw[1] + s_dht11.raw[2] + s_dht11.raw[3]);
    if (sum == s_dht11.raw[4]) {
        /* 使用 Seqlock 发布一致快照，任务侧无锁读取不会读到撕裂数据 */
        s_dht11.snapshot_seq++;
        DHT11_DMB();
        s_dht11.humidity    = s_dht11.raw[0];
        s_dht11.temperature = s_dht11.raw[2];
        s_dht11.is_valid    = 1U;
        DHT11_DMB();
        s_dht11.snapshot_seq++;

        s_dht11.last_err = DHT11_OK;
        s_dht11.success_count++;
        s_dht11.state = DHT11_STATE_IDLE;
    } else {
        dht11_abort_to_idle(DHT11_ERR_CHECKSUM, 0U);
    }
}

static void dht11_start_capture(uint32_t current_tick_ms)
{
    uint16_t now_us;

    dht11_hw_disable_exti();
    dht11_hw_stop_timer();

    s_dht11.bit_index = 0;
    s_dht11.raw[0] = 0;
    s_dht11.raw[1] = 0;
    s_dht11.raw[2] = 0;
    s_dht11.raw[3] = 0;
    s_dht11.raw[4] = 0;
    s_dht11.last_trigger_ms = current_tick_ms;
    s_dht11.has_triggered = 1U;
    s_dht11.sample_attempts++;

    /* 拉低总线并启动 18.5ms 定时事件后立即返回，零微秒阻塞 */
    s_dht11.state = DHT11_STATE_START_LOW;
    dht11_hw_gpio_out_low();
    now_us = dht11_hw_get_us();
    s_dht11.edge_ts_us = now_us;
    dht11_hw_arm_timer_us(now_us, DHT11_START_LOW_US);
}

static void dht11_on_timer_event(uint16_t now_us)
{
    switch (s_dht11.state) {
        case DHT11_STATE_START_LOW:
            /* 18.5ms 起始低电平结束：释放总线并开启 EXTI0 捕获传感器响应 */
            s_dht11.state = DHT11_STATE_WAIT_RESP_LOW;
            s_dht11.edge_ts_us = now_us;
            dht11_hw_gpio_input_pullup();
            dht11_hw_enable_exti();
            dht11_hw_arm_timer_us(now_us, DHT11_WAIT_RESP_LOW_TO_US);
            break;

        case DHT11_STATE_WAIT_RESP_LOW:
            dht11_abort_to_idle(DHT11_ERR_NO_RESP, 1U);
            break;

        case DHT11_STATE_WAIT_RESP_HIGH:
            dht11_abort_to_idle(DHT11_ERR_RESP_LOW_TO, 1U);
            break;

        case DHT11_STATE_WAIT_RESP_END:
            dht11_abort_to_idle(DHT11_ERR_RESP_HIGH_TO, 1U);
            break;

        case DHT11_STATE_READ_BIT_LOW:
        case DHT11_STATE_READ_BIT_HIGH:
            dht11_abort_to_idle(DHT11_ERR_BIT_TIMEOUT, 1U);
            break;

        default:
            dht11_hw_stop_timer();
            break;
    }
}

static void dht11_on_edge_event(uint8_t level, uint16_t now_us)
{
    uint16_t pulse_us = (uint16_t)(now_us - s_dht11.edge_ts_us);

    switch (s_dht11.state) {
        case DHT11_STATE_WAIT_RESP_LOW:
            /* 等待传感器拉低（下降沿）；若释放总线瞬间产生上升沿则忽略 */
            if (level == 0U) {
                s_dht11.state = DHT11_STATE_WAIT_RESP_HIGH;
                s_dht11.edge_ts_us = now_us;
                dht11_hw_arm_timer_us(now_us, DHT11_WAIT_RESP_HIGH_TO_US);
            }
            break;

        case DHT11_STATE_WAIT_RESP_HIGH:
            /* 传感器 80us 低响应结束，拉高（上升沿） */
            if (level != 0U) {
                if (pulse_us < DHT11_RESP_PULSE_MIN_US || pulse_us > DHT11_RESP_PULSE_MAX_US) {
                    dht11_abort_to_idle(DHT11_ERR_RESP_LOW_TO, 0U);
                } else {
                    s_dht11.state = DHT11_STATE_WAIT_RESP_END;
                    s_dht11.edge_ts_us = now_us;
                    dht11_hw_arm_timer_us(now_us, DHT11_WAIT_RESP_END_TO_US);
                }
            }
            break;

        case DHT11_STATE_WAIT_RESP_END:
            /* 传感器 80us 高响应结束，进入第 0 位起始低电平（下降沿） */
            if (level == 0U) {
                if (pulse_us < DHT11_RESP_PULSE_MIN_US || pulse_us > DHT11_RESP_PULSE_MAX_US) {
                    dht11_abort_to_idle(DHT11_ERR_RESP_HIGH_TO, 0U);
                } else {
                    s_dht11.state = DHT11_STATE_READ_BIT_LOW;
                    s_dht11.edge_ts_us = now_us;
                    dht11_hw_arm_timer_us(now_us, DHT11_BIT_LOW_TO_US);
                }
            }
            break;

        case DHT11_STATE_READ_BIT_LOW:
            /* 50us 位起始低电平结束，高电平开始（上升沿） */
            if (level != 0U) {
                if (pulse_us < DHT11_BIT_LOW_MIN_US || pulse_us > DHT11_BIT_LOW_MAX_US) {
                    dht11_abort_to_idle(DHT11_ERR_BAD_PULSE, 0U);
                } else {
                    s_dht11.state = DHT11_STATE_READ_BIT_HIGH;
                    s_dht11.edge_ts_us = now_us;
                    dht11_hw_arm_timer_us(now_us, DHT11_BIT_HIGH_TO_US);
                }
            }
            break;

        case DHT11_STATE_READ_BIT_HIGH:
            /* 数据位高电平结束（下降沿），按脉宽判决 0/1 */
            if (level == 0U) {
                if (pulse_us < DHT11_BIT_HIGH_MIN_US || pulse_us > DHT11_BIT_HIGH_MAX_US) {
                    dht11_abort_to_idle(DHT11_ERR_BAD_PULSE, 0U);
                    return;
                }

                uint8_t byte_idx = (uint8_t)(s_dht11.bit_index >> 3);
                uint8_t bit_val  = (pulse_us >= DHT11_BIT_ONE_THRESHOLD_US) ? 1U : 0U;
                s_dht11.raw[byte_idx] = (uint8_t)((s_dht11.raw[byte_idx] << 1) | bit_val);
                s_dht11.bit_index++;

                if (s_dht11.bit_index >= 40U) {
                    dht11_finish_and_verify();
                } else {
                    s_dht11.state = DHT11_STATE_READ_BIT_LOW;
                    s_dht11.edge_ts_us = now_us;
                    dht11_hw_arm_timer_us(now_us, DHT11_BIT_LOW_TO_US);
                }
            }
            break;

        default:
            dht11_hw_disable_exti();
            break;
    }
}

/* ============================================================================
 * 公共 API
 * ============================================================================ */

void DHT11_Init(void)
{
    s_dht11.snapshot_seq       = 0;
    s_dht11.temperature        = 0;
    s_dht11.humidity           = 0;
    s_dht11.is_valid           = 0;
    s_dht11.state              = DHT11_STATE_IDLE;
    s_dht11.last_err           = DHT11_OK;
    s_dht11.bit_index          = 0;
    s_dht11.edge_ts_us         = 0;
    s_dht11.last_trigger_ms    = 0;
    s_dht11.has_triggered      = 0;
    s_dht11.sample_attempts    = 0;
    s_dht11.success_count      = 0;
    s_dht11.checksum_err_count = 0;
    s_dht11.timeout_err_count  = 0;

    dht11_hw_init_peripherals();
}

void DHT11_FSM_Poll(uint32_t current_tick_ms)
{
    if (s_dht11.state == DHT11_STATE_IDLE) {
        if (!s_dht11.has_triggered ||
            (uint32_t)(current_tick_ms - s_dht11.last_trigger_ms) >= DHT11_SAMPLE_PERIOD_MS) {
            dht11_start_capture(current_tick_ms);
        }
    } else {
        /* 兜底超时保护：若极端情况下中断丢失，任务侧也能安全复位到 IDLE */
        if ((uint32_t)(current_tick_ms - s_dht11.last_trigger_ms) >= DHT11_WATCHDOG_TIMEOUT_MS) {
            dht11_abort_to_idle(DHT11_ERR_BIT_TIMEOUT, 1U);
        }
    }
}

uint8_t DHT11_GetResult(uint8_t *temp, uint8_t *humi)
{
    uint32_t s1, s2;
    uint8_t t, h, valid;

    do {
        s1 = s_dht11.snapshot_seq;
        if (s1 & 1U) {
            continue;
        }
        DHT11_DMB();
        t     = s_dht11.temperature;
        h     = s_dht11.humidity;
        valid = s_dht11.is_valid;
        DHT11_DMB();
        s2 = s_dht11.snapshot_seq;
    } while (s1 != s2);

    if (temp) *temp = t;
    if (humi) *humi = h;
    return valid;
}

uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi)
{
    /* 非阻塞兼容接口：直接读取最新一致快照，绝不进入阻塞忙等 */
    if (DHT11_GetResult(temp, humi)) {
        return DHT11_OK;
    }
    return (s_dht11.last_err != DHT11_OK) ? s_dht11.last_err : (uint8_t)DHT11_ERR_BUSY;
}

uint8_t DHT11_GetLastErr(void)
{
    return s_dht11.last_err;
}

void DHT11_GetStats(DHT11_Stats_t *stats)
{
    if (stats == 0) {
        return;
    }
    stats->sample_attempts    = s_dht11.sample_attempts;
    stats->success_count      = s_dht11.success_count;
    stats->checksum_err_count = s_dht11.checksum_err_count;
    stats->timeout_err_count  = s_dht11.timeout_err_count;
    stats->last_err           = s_dht11.last_err;
    stats->state              = (uint8_t)s_dht11.state;
}

/* ============================================================================
 * 中断服务函数（由 stm32f10x_it.c 转发）
 * ============================================================================ */

void DHT11_TIM2_IRQHandler(void)
{
#ifndef DHT11_UNIT_TEST
    if ((TIM2->SR & TIM_IT_CC1) && (TIM2->DIER & TIM_IT_CC1)) {
        uint16_t now_us = TIM2->CNT;
        TIM2->SR = (uint16_t)~TIM_IT_CC1;
        dht11_on_timer_event(now_us);
    }
#endif
}

void DHT11_EXTI0_IRQHandler(void)
{
#ifndef DHT11_UNIT_TEST
    if (EXTI->PR & EXTI_Line0) {
        uint16_t now_us = TIM2->CNT;
        uint8_t level   = (DHT11_PORT->IDR & DHT11_PIN) ? 1U : 0U;
        EXTI->PR = EXTI_Line0;
        dht11_on_edge_event(level, now_us);
    }
#endif
}

#ifdef DHT11_UNIT_TEST
void DHT11_Test_OnTimerEvent(uint16_t now_us)
{
    s_sim_now_us = now_us;
    if (s_sim_timer_enabled) {
        dht11_on_timer_event(now_us);
    }
}

void DHT11_Test_OnEdgeEvent(uint8_t pin_level, uint16_t now_us)
{
    s_sim_now_us = now_us;
    if (s_sim_exti_enabled) {
        dht11_on_edge_event(pin_level, now_us);
    }
}

uint16_t DHT11_Test_GetArmedTimeoutUs(void) { return s_sim_timer_enabled ? s_sim_armed_delay_us : 0U; }
uint8_t  DHT11_Test_IsExtiEnabled(void)     { return s_sim_exti_enabled; }
uint8_t  DHT11_Test_IsBusDrivenLow(void)    { return s_sim_bus_low; }
DHT11_State_t DHT11_Test_GetState(void)     { return s_dht11.state; }
#endif

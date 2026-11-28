#include "DHT11.h"
#include "Delay.h"
#include "FreeRTOS.h"
#include "task.h"

#define DHT11_PORT GPIOA
#define DHT11_PIN  GPIO_Pin_0
#define DHT11_RCC  RCC_APB2Periph_GPIOA

#define DHT11_SAMPLE_PERIOD_MS  1500 // 1.5秒刷新一次

static DHT11_Dev_t dht11_dev;
static uint8_t dht11_last_err = 0;

static void DHT11_Mode_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

static void DHT11_Mode_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; // 内部上拉输入
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_RCC, ENABLE);
    DHT11_Mode_Out();
    GPIO_SetBits(DHT11_PORT, DHT11_PIN); // 默认高电平空闲

    dht11_dev.temperature = 0;
    dht11_dev.humidity = 0;
    dht11_dev.is_valid = 0;
    dht11_dev.state = DHT11_STATE_IDLE;
    dht11_dev.state_tick = 0;
    dht11_dev.last_success_tick = 0;
    dht11_last_err = 0;
}

static uint8_t DHT11_Read_Byte(void)
{
    uint8_t i, data = 0;
    volatile uint16_t timeout;

    for (i = 0; i < 8; i++) {
        // 等待 50us 低电平结束
        timeout = 10000;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET) {
            if (--timeout == 0) return 0;
        }

        // 延时 40us 采样电平状态 (28us 为 0, 70us 为 1)
        Delay_us(40);

        if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET) {
            data |= (1 << (7 - i));
            // 等待高电平结束
            timeout = 10000;
            while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET) {
                if (--timeout == 0) break;
            }
        }
    }
    return data;
}

uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi)
{
    uint8_t buf[5];
    volatile uint16_t timeout;

    // 全程临界区保护 (18ms 拉低 + 4ms 读取 = 22ms 独占，杜绝多任务抢占打断微秒时序)
    taskENTER_CRITICAL();

    // 1. 主机发送起始信号：拉低 18ms
    DHT11_Mode_Out();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    Delay_us(18000);

    // 2. 主机拉高 30us 并切换输入
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    Delay_us(30);
    DHT11_Mode_In();

    // 3. 等待 DHT11 响应低电平 (80us)
    timeout = 10000;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET) {
        if (--timeout == 0) {
            taskEXIT_CRITICAL();
            DHT11_Mode_Out();
            GPIO_SetBits(DHT11_PORT, DHT11_PIN);
            dht11_last_err = 1; // 错误1: 未收到低电平响应 (无回应)
            return 1;
        }
    }

    // 等待响应高电平 (80us)
    timeout = 10000;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == RESET) {
        if (--timeout == 0) {
            taskEXIT_CRITICAL();
            DHT11_Mode_Out();
            GPIO_SetBits(DHT11_PORT, DHT11_PIN);
            dht11_last_err = 2; // 错误2: 低电平未释放
            return 2;
        }
    }

    // 等待响应高电平结束，准备数据传输
    timeout = 10000;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == SET) {
        if (--timeout == 0) {
            taskEXIT_CRITICAL();
            DHT11_Mode_Out();
            GPIO_SetBits(DHT11_PORT, DHT11_PIN);
            dht11_last_err = 3; // 错误3: 高电平未结束
            return 3;
        }
    }

    // 4. 读取 5 字节
    for (int i = 0; i < 5; i++) {
        buf[i] = DHT11_Read_Byte();
    }

    taskEXIT_CRITICAL();

    DHT11_Mode_Out();
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);

    // 校验和校验
    if (buf[4] == (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3])) {
        if (temp) *temp = buf[2];
        if (humi) *humi = buf[0];
        dht11_last_err = 0; // 成功！
        return 0;
    }

    dht11_last_err = 4; // 错误4: 校验和不匹配
    return 4;
}

void DHT11_FSM_Poll(uint32_t current_tick_ms)
{
    if (dht11_dev.state_tick == 0 || (current_tick_ms - dht11_dev.state_tick >= DHT11_SAMPLE_PERIOD_MS)) {
        dht11_dev.state_tick = current_tick_ms;

        uint8_t t = 0, h = 0;
        if (DHT11_Read_Data(&t, &h) == 0) {
            dht11_dev.temperature = t;
            dht11_dev.humidity    = h;
            dht11_dev.is_valid    = 1;
            dht11_dev.last_success_tick = current_tick_ms;
        } else {
            if (dht11_dev.last_success_tick == 0) {
                dht11_dev.is_valid = 0;
            }
        }
    }
}

uint8_t DHT11_GetResult(uint8_t *temp, uint8_t *humi)
{
    if (temp) *temp = dht11_dev.temperature;
    if (humi) *humi = dht11_dev.humidity;
    return dht11_dev.is_valid;
}

uint8_t DHT11_GetLastErr(void)
{
    return dht11_last_err;
}

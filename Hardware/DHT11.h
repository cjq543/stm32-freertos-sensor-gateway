#ifndef __DHT11_H
#define __DHT11_H

#include "stm32f10x.h"
#include <stdint.h>

typedef enum {
    DHT11_STATE_IDLE = 0,
    DHT11_STATE_START_LOW,
    DHT11_STATE_WAIT_RESPONSE,
    DHT11_STATE_READ_BITS,
    DHT11_STATE_CHECKSUM,
    DHT11_STATE_ERROR
} DHT11_State_t;

typedef struct {
    uint8_t  temperature;
    uint8_t  humidity;
    uint8_t  is_valid;
    DHT11_State_t state;
    uint32_t state_tick;
    uint32_t last_success_tick;
} DHT11_Dev_t;

void    DHT11_Init(void);
void    DHT11_FSM_Poll(uint32_t current_tick_ms);
uint8_t DHT11_GetResult(uint8_t *temp, uint8_t *humi);
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi);
uint8_t DHT11_GetLastErr(void);

#endif /* __DHT11_H */

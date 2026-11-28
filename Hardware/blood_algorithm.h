#ifndef __BLOOD_ALGORITHM_H
#define __BLOOD_ALGORITHM_H

#include <stdint.h>

#define WINDOW_SIZE 200 // 200点滑动时域窗口（100Hz下代表2秒数据）

typedef struct {
    uint8_t  finger_detected; // 是否检测到手指佩戴 (1: 佩戴, 0: 脱手)
    float    spo2;            // 血氧饱和度 (0~100.0%)
    uint16_t heart_rate;      // 心率 (BPM 40~200)
    float    ratio_r;         // 调制比 R
} BloodResult_t;

void Blood_Algorithm_Init(void);
void Blood_Algorithm_AddSample(uint32_t red, uint32_t ir);
uint8_t Blood_Algorithm_Calculate(BloodResult_t *result);

#endif /* __BLOOD_ALGORITHM_H */

#include "blood_algorithm.h"
#include <string.h>

#define MIN_FINGER_DC_THRESHOLD  45000 // 手指佩戴阈值，既隔绝环境光又保证贴手敏感
#define MIN_AC_THRESHOLD         80    // 脉搏 AC 交流波动阈值

static uint32_t window_red[WINDOW_SIZE];
static uint32_t window_ir[WINDOW_SIZE];
static uint16_t sample_count = 0;
static uint16_t head_idx = 0;
static float    filtered_bpm = 0.0f;
static float    filtered_spo2 = 0.0f;

void Blood_Algorithm_Init(void)
{
    memset(window_red, 0, sizeof(window_red));
    memset(window_ir, 0, sizeof(window_ir));
    sample_count = 0;
    head_idx = 0;
    filtered_bpm = 0.0f;
    filtered_spo2 = 0.0f;
}

void Blood_Algorithm_AddSample(uint32_t red, uint32_t ir)
{
    window_red[head_idx] = red;
    window_ir[head_idx]  = ir;

    head_idx = (head_idx + 1) % WINDOW_SIZE;
    if (sample_count < WINDOW_SIZE) {
        sample_count++;
    }
}

uint8_t Blood_Algorithm_Calculate(BloodResult_t *result)
{
    if (result == 0) return 0;

    // 尚未收集满一个完整的滑动窗口
    if (sample_count < WINDOW_SIZE) {
        result->finger_detected = 0;
        result->spo2 = 0.0f;
        result->heart_rate = 0;
        result->ratio_r = 0.0f;
        filtered_bpm = 0.0f;
        filtered_spo2 = 0.0f;
        return 0;
    }

    // 1. 第一步：基线直流分量提取（DC）
    uint64_t sum_red = 0;
    uint64_t sum_ir = 0;
    uint32_t max_red = 0, min_red = 0xFFFFFFFF;
    uint32_t max_ir = 0, min_ir = 0xFFFFFFFF;

    uint16_t i;
    for (i = 0; i < WINDOW_SIZE; i++) {
        uint32_t r = window_red[i];
        uint32_t ir = window_ir[i];

        sum_red += r;
        sum_ir  += ir;

        if (r > max_red) max_red = r;
        if (r < min_red) min_red = r;

        if (ir > max_ir) max_ir = ir;
        if (ir < min_ir) min_ir = ir;
    }

    float dc_red = (float)sum_red / (float)WINDOW_SIZE;
    float dc_ir  = (float)sum_ir  / (float)WINDOW_SIZE;

    // 脱手检测校验：若基线直流分量过低，视为未佩戴
    if (dc_ir < MIN_FINGER_DC_THRESHOLD) {
        result->finger_detected = 0;
        result->spo2 = 0.0f;
        result->heart_rate = 0;
        result->ratio_r = 0.0f;
        filtered_bpm = 0.0f;
        filtered_spo2 = 0.0f;
        return 0;
    }

    // 2. 第二步：动态脉冲交流提取（AC 峰峰值）
    float ac_red = (float)(max_red - min_red);
    float ac_ir  = (float)(max_ir - min_ir);

    // 交流信号过弱判定为未贴紧
    if (ac_ir < MIN_AC_THRESHOLD || ac_red < MIN_AC_THRESHOLD) {
        result->finger_detected = 1;
        result->spo2 = (uint8_t)(filtered_spo2 + 0.5f);
        result->heart_rate = (uint16_t)(filtered_bpm + 0.5f);
        result->ratio_r = 0.0f;
        return 1;
    }

    // 3. 第三步：比值比与标定映射
    float ratio_red = ac_red / dc_red;
    float ratio_ir  = ac_ir  / dc_ir;
    if (ratio_ir < 0.00001f) {
        return 0;
    }

    float R = ratio_red / ratio_ir;
    result->ratio_r = R;

    // 容错校验
    if (R < 0.15f || R > 2.8f) {
        result->finger_detected = 1;
        result->spo2 = (uint8_t)(filtered_spo2 + 0.5f);
        result->heart_rate = (uint16_t)(filtered_bpm + 0.5f);
        return 1;
    }

    // 医疗标定二次拟合曲线：SpO2 = -45.060 * R^2 + 30.354 * R + 94.845
    float calc_spo2 = -45.060f * R * R + 30.354f * R + 94.845f;
    if (calc_spo2 > 100.0f) calc_spo2 = 100.0f;
    if (calc_spo2 < 85.0f)  calc_spo2 = 85.0f;

    if (filtered_spo2 < 50.0f) {
        filtered_spo2 = calc_spo2;
    } else {
        filtered_spo2 = filtered_spo2 * 0.8f + calc_spo2 * 0.2f;
    }

    // 4. 对 200 点波形执行 3 点轻量平均，保留波峰特征
    uint32_t smoothed_ir[WINDOW_SIZE];
    for (i = 1; i < WINDOW_SIZE - 1; i++) {
        smoothed_ir[i] = (window_ir[i-1] + window_ir[i] + window_ir[i+1]) / 3;
    }

    // 5. 心率波峰检测（自适应阈值）
    float threshold = dc_ir + 0.25f * ac_ir;
    uint16_t peak_indices[12];
    uint8_t peak_count = 0;

    for (i = 2; i < WINDOW_SIZE - 2 && peak_count < 12; i++) {
        uint32_t cur = smoothed_ir[i];
        if (cur > threshold &&
            cur > smoothed_ir[i-1] && cur >= smoothed_ir[i+1]) {
            
            // 距离上一个波峰至少 38 个采样点（380ms 对应最高约 158 BPM）
            if (peak_count == 0 || (i - peak_indices[peak_count - 1]) >= 38) {
                peak_indices[peak_count++] = i;
            }
        }
    }

    // 6. 心率估算与智能二倍频归算
    if (peak_count >= 2) {
        uint32_t total_interval = 0;
        uint8_t valid_pairs = 0;

        for (i = 1; i < peak_count; i++) {
            uint16_t interval = peak_indices[i] - peak_indices[i - 1];
            // 单个脉搏周期合理范围: 38~150 个采样点 (40~158 BPM)
            if (interval >= 38 && interval <= 150) {
                total_interval += interval;
                valid_pairs++;
            }
        }

        if (valid_pairs > 0) {
            float avg_interval = (float)total_interval / (float)valid_pairs;
            float raw_bpm = (60.0f * 100.0f) / avg_interval;

            // 智能二倍频重搏波归算：若测出 110~150 BPM，而人体静坐心率一般为 55~80
            if (raw_bpm >= 110.0f && raw_bpm <= 150.0f) {
                raw_bpm /= 2.0f; // 归算为主峰周期
            }

            if (raw_bpm >= 50.0f && raw_bpm <= 120.0f) {
                if (filtered_bpm < 30.0f) {
                    filtered_bpm = raw_bpm;
                } else {
                    // 指数平滑滤波
                    filtered_bpm = filtered_bpm * 0.7f + raw_bpm * 0.3f;
                }
            }
        }
    }

    result->finger_detected = 1;
    result->spo2 = (uint8_t)(filtered_spo2 + 0.5f);
    result->heart_rate = (uint16_t)(filtered_bpm + 0.5f);

    return 1;
}

#include "stm32f10x.h"
#include <stdio.h>
#include <string.h>

/* FreeRTOS 头文件 */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

/* 硬件外设与功能模块 */
#include "Delay.h"
#include "usart2.h"
#include "DHT11.h"
#include "AD.h"         // MQ-135 模拟量采集
#include "Buzzer.h"     // 蜂鸣器驱动
#include "OLED.h"       // OLED 屏幕驱动
#include "ring_buffer.h"
#include "MAX30102.h"
#include "blood_algorithm.h"

/* Wi-Fi 与服务器配置 工位笔记本热点*/
 #define WIFI_SSID       "FALL"               // Wi-Fi 热点名称
 #define WIFI_PWD        "12345678"           // Wi-Fi 密码
 #define SERVER_IP       "192.168.137.1"      // 电脑端/服务器 IP
 #define SERVER_PORT     "8088"               // TCP 监听端口

// //寝室主机热点
// #define WIFI_SSID       "SPRING"               // Wi-Fi 热点名称
// #define WIFI_PWD        "12345678"           // Wi-Fi 密码
// #define SERVER_IP       "192.168.137.1"      // 电脑端/服务器 IP
// #define SERVER_PORT     "8088"               // TCP 监听端口

/* 气体安全报警阈值 */
#define GAS_ALARM_THRESHOLD  2000

/* ARQ 协议参数定义 */
#define FRAME_HEAD_1    0xAA
#define FRAME_HEAD_2    0x55
#define ACK_CODE        0x06
#define ARQ_TIMEOUT_MS  400                  // 等待 ACK 超时时间 (400ms，为 Wi-Fi 空口往返留足裕量)
#define ARQ_MAX_RETRY   3                    // 最大重试次数

/* 共享传感器数据结构体 */
typedef struct {
    uint8_t  temp;
    uint8_t  humi;
    uint16_t gas_raw;
    uint8_t  alarm_status;
    uint8_t  finger_detected;
    uint16_t heart_rate;
    uint8_t  spo2;
    uint8_t  net_status; // 0: 初始化中, 1: 联网正常, 2: 重传中, 3: 通信失败
} SystemData_t;

static SystemData_t g_sys_data;
static SemaphoreHandle_t xDataMutex = NULL;

/* 任务句柄与任务声明 */
static TaskHandle_t xHandleTaskPPGAcquire    = NULL;
static TaskHandle_t xHandleTaskSensorProcess = NULL;
static TaskHandle_t xHandleTaskWiFiComm      = NULL;

void vTaskPPGAcquire(void *pvParameters);
void vTaskSensorProcess(void *pvParameters);
void vTaskWiFiComm(void *pvParameters);

static int last_rx_len = 0;
static char last_rx_show[12] = {0};
static uint8_t wifi_err_code = 0;

static int ESP8266_SendCmd(const char *cmd, const char *expect, uint32_t timeout_ms, int retry)
{
    char rx[128];
    int i, n;

    for (i = 0; i < retry; i++) {
        USART2_FlushRx();
        USART2_SendString((char *)cmd);
        n = USART2_ReceiveString(rx, sizeof(rx), timeout_ms);
        last_rx_len = n;
        if (n > 0) {
            strncpy(last_rx_show, rx, 11);
            last_rx_show[11] = '\0';
        } else {
            strcpy(last_rx_show, "0B");
        }
        if (n > 0 && strstr(rx, expect) != NULL) {
            return 0; // 匹配期望
        }
        Delay_ms(300);
    }
    return 1;
}

static uint8_t ESP8266_Connect(void)
{
    char cmd[128];

    // 1. 快速嗅探是否已经在 AT 指令模式；仅在无响应时才执行慢速 +++ 退透传
    OLED_ShowString(2, 1, "1. AT Test...   ");
    USART2_FlushRx();
    USART2_SendString("AT\r\n");
    char rx_probe[32] = {0};
    int probe_n = USART2_ReceiveString(rx_probe, sizeof(rx_probe), 300);
    if (probe_n == 0 || strstr(rx_probe, "OK") == NULL) {
        // 未收到 OK，可能停留在透传模式，必须执行前后带静默的 +++ 退出
        Delay_ms(1000);
        USART2_FlushRx();
        USART2_SendString("+++");
        Delay_ms(1000);
        USART2_FlushRx();
        USART2_SendString("AT+CIPMODE=0\r\n");
        Delay_ms(300);
        USART2_FlushRx();
    }
    if (ESP8266_SendCmd("AT\r\n", "OK", 3000, 5) != 0) {
        wifi_err_code = 1; // 模组无 AT 响应
        return 1;
    }
    ESP8266_SendCmd("ATE0\r\n", "OK", 1000, 2);

    // 2. Station 模式
    OLED_ShowString(2, 1, "2. Mode Station ");
    if (ESP8266_SendCmd("AT+CWMODE=1\r\n", "OK", 2000, 3) != 0) {
        wifi_err_code = 2; // CWMODE 失败
        return 2;
    }

    // 3. 断开旧 WiFi 并连接新热点
    ESP8266_SendCmd("AT+CWQAP\r\n", "OK", 1000, 2);
    Delay_ms(400);

    OLED_ShowString(2, 1, "3. Connect WiFi ");
    sprintf(cmd, "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PWD);
    USART2_FlushRx();
    USART2_SendString(cmd);

    char rx_wifi[128] = {0};
    int n_wifi = USART2_ReceiveString(rx_wifi, sizeof(rx_wifi), 15000);
    last_rx_len = n_wifi;
    if (n_wifi > 0) {
        // 提取有用信息（过滤换行）
        int j = 0;
        for (int k = 0; k < n_wifi && j < 11; k++) {
            if (rx_wifi[k] >= 32 && rx_wifi[k] < 127) {
                last_rx_show[j++] = rx_wifi[k];
            }
        }
        last_rx_show[j] = '\0';
    } else {
        strcpy(last_rx_show, "Timeout");
    }

    if (strstr(rx_wifi, "WIFI GOT IP") == NULL && strstr(rx_wifi, "OK") == NULL) {
        wifi_err_code = 3; // 连热点失败
        return 3;
    }

    // 4. 连 TCP 服务器 (8088 端口)
    OLED_ShowString(2, 1, "4. Connect TCP  ");
    sprintf(cmd, "AT+CIPSTART=\"TCP\",\"%s\",%s\r\n", SERVER_IP, SERVER_PORT);
    if (ESP8266_SendCmd(cmd, "OK", 7000, 2) != 0) {
        USART2_SendString("AT+CIPCLOSE\r\n");
        Delay_ms(500);
        if (ESP8266_SendCmd(cmd, "OK", 7000, 2) != 0) {
            wifi_err_code = 4; // 连 TCP 失败（检查 server.py 是否启动或 IP 是否正确）
            return 4;
        }
    }

    // 5. 开启透传模式
    OLED_ShowString(2, 1, "5. Enter PassTh ");
    if (ESP8266_SendCmd("AT+CIPMODE=1\r\n", "OK", 1500, 2) != 0) {
        wifi_err_code = 5;
        return 5;
    }
    if (ESP8266_SendCmd("AT+CIPSEND\r\n", ">", 3000, 2) != 0) {
        wifi_err_code = 6;
        return 6;
    }

    wifi_err_code = 0; // 成功
    return 0;
}

/* ====================================================================
 * Task 1: vTaskPPGAcquire (高优 Priority 4)
 * 周期 10ms (100Hz)，读取 MAX30102 FIFO 并压入 Ring Buffer
 * ==================================================================== */
void vTaskPPGAcquire(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10ms 周期
    uint32_t red = 0, ir = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 从 MAX30102 硬件 FIFO 读取采样点
        if (MAX30102_ReadFIFO(&red, &ir) == 0) {
            // 压入环形缓冲区池
            PPG_Buf_Put(red, ir);
        }
    }
}

/* ====================================================================
 * Task 2: vTaskSensorProcess (中优 Priority 3)
 * 50ms 轮询：消费 Ring Buffer、运行血氧/心率算法、DHT11 FSM、MQ-135 采集、OLED 刷新
 * ==================================================================== */
void vTaskSensorProcess(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(50); // 50ms 轮询
    uint32_t current_tick_ms;
    uint32_t red_val, ir_val;
    BloodResult_t blood_res;
    char line_buf[20];
    uint8_t oled_refresh_div = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        current_tick_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        // 1. 消费 Ring Buffer 中的所有可用 PPG 数据
        while (PPG_Buf_Get(&red_val, &ir_val)) {
            Blood_Algorithm_AddSample(red_val, ir_val);
        }

        // 2. 运行滑动窗口算法提取血氧与心率
        Blood_Algorithm_Calculate(&blood_res);

        // 3. 驱动 DHT11 非阻塞有限状态机
        DHT11_FSM_Poll(current_tick_ms);

        // 4. 采集 MQ-135 模拟量
        uint16_t gas = AD_GetValue();
        uint8_t alarm = (gas > GAS_ALARM_THRESHOLD) ? 1 : 0;
        if (alarm) {
            Buzzer_ON();
        } else {
            Buzzer_OFF();
        }

        // 5. 更新全局共享系统数据
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            DHT11_GetResult(&g_sys_data.temp, &g_sys_data.humi);
            g_sys_data.gas_raw         = gas;
            g_sys_data.alarm_status    = alarm;
            g_sys_data.finger_detected = blood_res.finger_detected;
            g_sys_data.heart_rate      = blood_res.heart_rate;
            g_sys_data.spo2            = (uint8_t)(blood_res.spo2 + 0.5f);
            xSemaphoreGive(xDataMutex);
        }

        // 6. 刷新 OLED 屏幕显示 (每 200ms 刷新一次, 4 * 50ms)
        if (++oled_refresh_div >= 4) {
            oled_refresh_div = 0;

            // 第一行: T:25C H:45% G:1250 或显示具体错误码 E:1
            if (g_sys_data.temp > 0 || g_sys_data.humi > 0) {
                sprintf(line_buf, "T:%2d H:%2d G:%4d", g_sys_data.temp, g_sys_data.humi, g_sys_data.gas_raw);
            } else {
                sprintf(line_buf, "T:-- H:-- E:%d G:%3d", DHT11_GetLastErr(), g_sys_data.gas_raw);
            }
            OLED_ShowString(1, 1, line_buf);

            // 第二行: 心率与血氧显示 (脱手提示)
            if (g_sys_data.finger_detected && g_sys_data.spo2 > 0) {
                sprintf(line_buf, "HR:%3d SpO2:%2d%%", g_sys_data.heart_rate, g_sys_data.spo2);
            } else {
                sprintf(line_buf, "HR:--- SpO2:--%%");
            }
            OLED_ShowString(2, 1, line_buf);

            // 第三行: 报警状态
            if (g_sys_data.alarm_status) {
                OLED_ShowString(3, 1, "Status: ALARM!! ");
            } else {
                OLED_ShowString(3, 1, "Status: Normal  ");
            }

            // 第四行: 网络与 ARQ 状态
            switch (g_sys_data.net_status) {
                case 1:  OLED_ShowString(4, 1, "Net: Transmit OK"); break;
                case 2:  OLED_ShowString(4, 1, "Net: ARQ Retrying"); break;
                case 3:
                    if (wifi_err_code == 1) {
                        if (last_rx_len == 0) OLED_ShowString(4, 1, "Err:NoAT chk PA3");
                        else OLED_ShowString(4, 1, "Err:AT No OK   ");
                    }
                    else if (wifi_err_code == 3) OLED_ShowString(4, 1, "Err:Hotspot(2.4G)");
                    else if (wifi_err_code == 4) OLED_ShowString(4, 1, "Err:TCP 8088 Fail");
                    else OLED_ShowString(4, 1, "Net: COMM ERROR ");
                    break;
                default: OLED_ShowString(4, 1, "Net: Connecting "); break;
            }
        }
    }
}

/* ====================================================================
 * Task 3: vTaskWiFiComm (低优/阻塞 Priority 2)
 * Wi-Fi 联网 + 停等 ARQ 协议 (带超时重传与 ACK 确认机制)
 * ==================================================================== */
void vTaskWiFiComm(void *pvParameters)
{
    uint8_t seq = 0;
    uint8_t tx_frame[16];
    uint8_t rx_ack[8];
    uint8_t retry_count;
    uint8_t ack_received;

    // 先等待 ESP8266 硬件 Boot 与外设稳定 (2 秒)
    vTaskDelay(pdMS_TO_TICKS(2000));

    for (;;) {
        // 如果当前尚未成功连入网络，则尝试连接
        if (g_sys_data.net_status != 1) {
            g_sys_data.net_status = 0; // Connecting
            if (ESP8266_Connect() == 0) {
                g_sys_data.net_status = 1; // Transmit OK
            } else {
                g_sys_data.net_status = 3; // 失败，展示具体错误
                vTaskDelay(pdMS_TO_TICKS(3000)); // 3秒后自动再次重试连网
                continue;
            }
        }

        // 每秒上报一次
        vTaskDelay(pdMS_TO_TICKS(1000));

        // 1. 获取最新传感器数据快照
        SystemData_t snap;
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            snap = g_sys_data;
            xSemaphoreGive(xDataMutex);
        } else {
            continue;
        }

        // 2. 组装停等 ARQ 数据帧
        // [0xAA, 0x55] [Seq] [Len=8] [Temp, Humi, Gas_H, Gas_L, Alarm, Finger, HR, SpO2] [CheckSum]
        seq++;
        tx_frame[0] = FRAME_HEAD_1;
        tx_frame[1] = FRAME_HEAD_2;
        tx_frame[2] = seq;
        tx_frame[3] = 8; // 8 字节 Payload
        tx_frame[4] = snap.temp;
        tx_frame[5] = snap.humi;
        tx_frame[6] = (uint8_t)(snap.gas_raw >> 8);
        tx_frame[7] = (uint8_t)(snap.gas_raw & 0xFF);
        tx_frame[8] = snap.alarm_status;
        tx_frame[9] = snap.finger_detected;
        tx_frame[10] = (uint8_t)snap.heart_rate;
        tx_frame[11] = snap.spo2;

        // 计算 CheckSum (从 Seq 到 Payload 结束)
        uint8_t checksum = 0;
        uint8_t i;
        for (i = 2; i < 12; i++) {
            checksum += tx_frame[i];
        }
        tx_frame[12] = checksum;

        // 3. 停等 ARQ 发送状态机
        retry_count = 0;
        ack_received = 0;

        while (retry_count < ARQ_MAX_RETRY && !ack_received) {
            if (retry_count > 0) {
                g_sys_data.net_status = 2; // 重传中
            }

            // 发送数据帧 (共 13 字节)
            USART2_FlushRx();
            USART2_SendBuf(tx_frame, 13);

            // 等待 ACK 响应 (超时 200ms)
            // 期望响应: [0xAA, 0x55, Seq, 0x01, ACK_CODE(0x06), CheckSum] 共 6 字节
            int rx_len = USART2_ReceiveBuf(rx_ack, sizeof(rx_ack), ARQ_TIMEOUT_MS);
            if (rx_len >= 6) {
                if (rx_ack[0] == FRAME_HEAD_1 && rx_ack[1] == FRAME_HEAD_2) {
                    if (rx_ack[2] == seq && rx_ack[4] == ACK_CODE) {
                        // 收到匹配的 Seq ACK
                        ack_received = 1;
                        g_sys_data.net_status = 1; // 传输正常
                        break;
                    }
                }
            }

            retry_count++;
        }

        // 若超过 3 次重发仍未收到应答，触发通信异常
        if (!ack_received) {
            g_sys_data.net_status = 3; // COMM_ERROR
            // 若多次重试均无回包，可能是 TCP 断开，重置网络状态触发下次重连
            // g_sys_data.net_status = 0;
        }
    }
}

/* ====================================================================
 * 主函数
 * ==================================================================== */
int main(void)
{
    // 1. 设置 NVIC 优先级分组为 Group 4 (全抢占优先级，FreeRTOS 官方强力推荐)
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    // 2. 硬件模块初始化
    OLED_Init();
    AD_Init();            // PA1 (MQ-135)
    DHT11_Init();         // PA0 (DHT11 状态机模式)
    Buzzer_Init();        // PB0 (蜂鸣器)
    USART2_Init(115200);  // PA2, PA3 (ESP8266 串口)
    PPG_Buf_Init();       // 初始化 Ring Buffer
    Blood_Algorithm_Init();

    // 3. 初始化 MAX30102 (PB6 SCL, PB7 SDA)
    OLED_ShowString(1, 1, "System Starting.");
    if (MAX30102_Init() == 0) {
        OLED_ShowString(2, 1, "MAX30102: OK    ");
    } else {
        OLED_ShowString(2, 1, "MAX30102: Fail! ");
    }
    Delay_ms(600);
    OLED_Clear();

    // 4. 在单线程下优先初始化 ESP8266 联网 (独占串口，无任务抢占打断)
    OLED_ShowString(1, 1, "ESP8266 Init...");
    if (ESP8266_Connect() == 0) {
        g_sys_data.net_status = 1;
        OLED_ShowString(2, 1, "WiFi: Connected!");
    } else {
        g_sys_data.net_status = 3;
        if (wifi_err_code == 1) {
            OLED_ShowString(3, 1, "AT Fail! n=0    ");
            OLED_ShowString(4, 1, "ESP RedLED Off? ");
        } else if (wifi_err_code == 3) {
            OLED_ShowString(3, 1, "WiFi Fail:      ");
            OLED_ShowString(4, 1, last_rx_show);
        } else if (wifi_err_code == 4) {
            OLED_ShowString(3, 1, "TCP Fail(8088): ");
            OLED_ShowString(4, 1, last_rx_show);
        }
        Delay_ms(3000);
    }
    OLED_Clear();

    // 5. 创建互斥量
    xDataMutex = xSemaphoreCreateMutex();

    // 6. 创建 3 个 FreeRTOS 任务
    // Task 1: 高优 PPG 采集 (Priority 4)
    xTaskCreate(vTaskPPGAcquire,
                "PPGAcquire",
                128,
                NULL,
                4,
                &xHandleTaskPPGAcquire);

    // Task 2: 中优 传感器状态机与算法处理 (Priority 3)
    xTaskCreate(vTaskSensorProcess,
                "SensorProcess",
                256,
                NULL,
                3,
                &xHandleTaskSensorProcess);

    // Task 3: 低优 Wi-Fi 通信与 ARQ 协议 (Priority 2)
    xTaskCreate(vTaskWiFiComm,
                "WiFiComm",
                256,
                NULL,
                2,
                &xHandleTaskWiFiComm);

    // 6. 启动 FreeRTOS 调度器
    vTaskStartScheduler();

    // 如果运行到此处，说明内存堆空间不足创建空闲任务失败
    while (1);
}

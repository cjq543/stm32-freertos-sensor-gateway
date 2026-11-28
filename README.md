# STM32F103 + FreeRTOS Real-Time Sensor Gateway & Reliable ARQ Transport

基于 **STM32F103C8T6 + FreeRTOS** 的高实时多传感器采集网关与跨平台可靠传输系统，集成 **MAX30102（PPG 心率/血氧）**、**DHT11（温湿度）**、**MQ-135（空气质量 ADC）**、**OLED 分屏显示** 以及 **ESP8266 Wi-Fi 透传 + 自定义停等 ARQ（Stop-and-Wait）二进制协议**。

![Hardware Prototype](assets/hardware_bench.jpg)

---

## 核心工程亮点

1. **三层抢占式 FreeRTOS 多任务架构**（`User/main.c`）
   - **高优先级采集任务**：基于 `vTaskDelayUntil` 实现严格 **100 Hz（10 ms）周期性 PPG 采集**，消除 `vTaskDelay` 累积漂移；
   - **中优先级解算与显示任务**：从无锁缓冲区消费原始数据，执行滑动窗口 DC/AC 提取、双波长比值 SpO2 估算与佩戴检测，并通过 `Mutex` 安全更新全局数据快照与 OLED 分屏显示；
   - **低优先级通信任务**：独立负责 ESP8266 透传发送与 ARQ 超时重传，彻底隔离网络 I/O 阻塞对实时采样的影响。

2. **位掩码 SPSC 无锁环形缓冲区**（`Hardware/ring_buffer.h`, `Hardware/ring_buffer.c`）
   - 单生产者-单消费者（SPSC）模型，读写指针 `volatile uint16_t head/tail` 各自单端修改，解耦 100 Hz 采集与算法消费；
   - 缓冲区大小固定为 $2^8 = 256$（`PPG_BUF_SIZE`），采用 `idx & 0xFF` 位掩码替代取模 `%` 指令，并记录 `drop_count` 溢出统计。

3. **单总线驱动非阻塞有限状态机（FSM）重构**（`Hardware/DHT11.c`）
   - 消除传统单总线驱动中长时间微秒级死等对 RTOS 100 Hz 实时调度周期的破坏。

4. **自定义二进制帧协议与停等 ARQ 可靠传输**（`User/main.c`, `server/server.py`）
   - 下位机实现 **400 ms 超时 + 最多 3 次重发** 的停等 ARQ 机制；
   - Python TCP 服务端（监听端口 `8088`）负责帧头同步、校验和验证、基于 `Seq` 的**重传帧去重识别**以及 `ACK (0x06)` 应答。

---

## 系统数据流架构

```mermaid
flowchart LR
    A["MAX30102 (I2C FIFO)\n18-bit Red / IR"] -->|"100 Hz vTaskDelayUntil"| B["SPSC Lock-Free Ring Buffer\n(256 slots, Bitmask 0xFF)"]
    C["DHT11 (Non-blocking FSM)\nMQ-135 (ADC)"] --> D["Algo & Display Task\n(DC/AC SpO2 + OLED)"]
    B --> D
    D -->|"Mutex Snapshot"| E["Wi-Fi Comm Task\n(Stop-and-Wait ARQ, 400ms × 3)"]
    E -->|"ESP8266 TCP :8088"| F["Python TCP Server\n(Checksum + Seq Dedup + ACK 0x06)"]
```

---

## 自定义二进制通信帧格式

| 字段 | 长度 | 说明 |
| :--- | :---: | :--- |
| `Header` | 2 B | 固定帧头 `0xAA 0x55`（用于流式字节同步） |
| `Seq` | 1 B | 递增帧序号（服务端用于去重识别） |
| `Length` | 1 B | Payload 长度（当前固定为 `8`） |
| `Payload` | 8 B | `Temp(1B)` + `Humi(1B)` + `Gas_ADC(2B, BE)` + `Alarm(1B)` + `Finger(1B)` + `HR(1B)` + `SpO2(1B)` |
| `Checksum` | 1 B | `(Seq + Length + sum(Payload)) & 0xFF` |

---

## 目录结构

```text
├── User/                  # main.c (FreeRTOS 三层任务、ESP8266 初始化、ARQ 状态机) & 中断配置
├── Hardware/
│   ├── ring_buffer.h/.c   # SPSC 位掩码无锁环形缓冲区 (256 slots)
│   ├── MAX30102.h/.c      # I2C 驱动与硬件 FIFO 读取
│   ├── blood_algorithm.*  # 滑动窗口 DC/AC 峰峰值提取与 SpO2 / 心率估算
│   ├── DHT11.h/.c         # 单总线温湿度非阻塞驱动
│   ├── OLED.h/.c          # OLED 分屏状态显示
│   ├── usart2.h/.c        # ESP8266 串口收发驱动
│   └── AD/Buzzer/Key/LED  # MQ-135 ADC 与外设交互驱动
├── FreeRTOS/              # FreeRTOS 内核源码与 FreeRTOSConfig.h
├── System/                # 系统延时与基础工具
├── server/
│   └── server.py          # Python TCP 8088 服务端（帧解析、Checksum 校验、去重与 ACK）
├── Project.uvprojx        # Keil MDK-ARM 工程文件
└── assets/                # 硬件实物联调图
```

---

## 快速运行

1. **上位机服务端**：
   ```bash
   python server/server.py
   ```
2. **下位机固件**：
   - 使用 Keil MDK-ARM 打开 `Project.uvprojx`，在 `User/main.c` 中修改 `WIFI_SSID`、`WIFI_PWD`、`SERVER_IP` 后编译烧录至 STM32F103C8T6。

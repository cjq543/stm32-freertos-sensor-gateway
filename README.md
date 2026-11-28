# STM32F103 + FreeRTOS Real-Time Sensor Gateway & Reliable ARQ Transport

基于 **STM32F103C8T6 + FreeRTOS** 的多传感器采集网关与跨平台可靠传输系统，集成 **MAX30102（PPG 心率/血氧）**、**DHT11（温湿度）**、**MQ-135（空气质量 ADC）**、**OLED 分屏显示** 以及 **ESP8266 Wi-Fi 透传 + 自定义停等 ARQ（Stop-and-Wait）二进制协议**。

![Hardware Prototype](assets/hardware_bench.jpg)

---

## 核心工程实现

1. **三层抢占式 FreeRTOS 多任务架构**（`User/main.c`）
   - **高优先级采集任务（Priority 4）**：使用 `vTaskDelayUntil` 以 **10 ms 周期（100 Hz 调度）** 唤醒，读取 MAX30102 硬件 FIFO 读写指针与溢出计数（`MAX30102_ReadFIFOBurst`），仅将非空 FIFO 中的真实新样本压入环形缓冲区，支持偶发延迟时的积压排空，并独立统计唤醒次数、有效样本数、硬件 FIFO 溢出及软件缓冲丢弃计数；
   - **中优先级解算与显示任务（Priority 3）**：以 50 ms 周期从无锁缓冲区消费 PPG 原始数据，执行 200 点滑动窗口（对应 100 Hz 下 2 秒数据）DC/AC 提取、双波长比值 SpO2 估算与佩戴检测，同时驱动 DHT11 异步状态机周期触发、采集 MQ-135，并通过 `Mutex` 更新全局数据快照与 OLED 分屏显示；
   - **低优先级通信任务（Priority 2）**：将 ESP8266 透传发送与停等 ARQ 重传解耦到低优先级任务中，降低网络 I/O 阻塞对高频采集任务的影响。

2. **MAX30102 100 Hz 有效采样配置与 FIFO 诊断**（`Hardware/MAX30102.h`, `Hardware/MAX30102.c`）
   - 寄存器配置为 `REG_FIFO_CONFIG = 0x1F`（`SMP_AVE = 000`，关闭硬件 2 次采样平均，`FIFO_ROLLOVER_EN = 1`）与 `REG_SPO2_CONFIG = 0x27`（`SPO2_SR = 100 Hz`，18-bit ADC，411 μs 脉宽），使硬件 FIFO 有效输出速率与 100 Hz 心率算法采样率一致；
   - 每次轮询先检查 `FIFO_WR_PTR`、`FIFO_RD_PTR` 与 `OVF_COUNTER`，避免将空 FIFO 误读为新样本。

3. **位掩码 SPSC 无锁环形缓冲区**（`Hardware/ring_buffer.h`, `Hardware/ring_buffer.c`）
   - 单生产者-单消费者（SPSC）模型，读写指针 `volatile uint16_t head/tail` 各自单端修改，解耦 PPG 采集与算法消费；
   - 缓冲区大小固定为 $2^8 = 256$（`PPG_BUF_SIZE`），采用 `idx & 0xFF` 位掩码替代取模 `%` 指令，并记录 `drop_count` 溢出统计。

4. **DHT11 真异步非阻塞有限状态机（FSM）**（`Hardware/DHT11.h`, `Hardware/DHT11.c`, `User/stm32f10x_it.c`）
   - 采用 **TIM2 1 MHz 微秒计数/CC1 比较中断 + PA0 EXTI0 双边沿中断**（独立于 `System/Delay.c` 使用的 `TIM4`），保留原有三层任务结构与 PA0 接线；
   - 完整状态流转：`IDLE -> START_LOW (18.5 ms 定时) -> WAIT_RESP_LOW -> WAIT_RESP_HIGH -> WAIT_RESP_END -> READ_BIT_LOW/HIGH (40 bit 脉宽判决) -> CHECKSUM -> IDLE`（任意超时/缺边沿/校验错误进入 `ERROR` 清理释放资源后自动回到 `IDLE` 并在下周期重试）；
   - `TIM2_IRQn` 与 `EXTI0_IRQn` 在 NVIC Group 4 下均设为抢占优先级 `6`（`>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`），两者互不嵌套且 ISR 内不调用任何 FreeRTOS API；任务侧通过 Seqlock 无锁读取一致快照，`DHT11_Read_Data()` 保持非阻塞。

5. **自定义二进制帧协议与停等 ARQ 可靠传输**（`User/arq_protocol.h`, `Hardware/usart2.c`, `User/main.c`, `server/server.py`）
   - 下位机实现 **首次发送 + 最多 3 次重发（共最多 4 次发送）** 的停等 ARQ，每次重发保持相同序号与负载，单次等待采用 **400 ms 明确总期限**（无符号差值防计时回绕，不会被逐字节杂数据重置），收到完整且校验通过的 6 字节 ACK 后立即结束等待；
   - Python TCP 服务端（监听端口 `8088`）按连接维护独立有界接收缓冲区，支持任意位置拆包/半帧拼接、多帧粘包循环解析、前导杂字节/错误长度/校验错误重同步；按连接保存去重状态（覆盖 `255 -> 0` 回绕、连接重建自动重置），重复帧仍回复 ACK 且避免重复执行业务处理。

---

## 系统数据流架构

```mermaid
flowchart LR
    A["MAX30102 (I2C FIFO)\n18-bit Red / IR (SMP_AVE=1, 100Hz)"] -->|"10ms vTaskDelayUntil + FIFO Burst"| B["SPSC Lock-Free Ring Buffer\n(256 slots, Bitmask 0xFF)"]
    C["DHT11 (TIM2+EXTI0 Async FSM)\nMQ-135 (ADC)"] --> D["Algo & Display Task\n(50ms, DC/AC SpO2 + OLED)"]
    B --> D
    D -->|"Mutex Snapshot"| E["Wi-Fi Comm Task\n(Stop-and-Wait ARQ, 400ms, 1+3 Retries)"]
    E -->|"ESP8266 TCP :8088"| F["Python TCP Server\n(Stream Buffer + Checksum + Per-Conn Dedup + ACK)"]
```

---

## 自定义二进制通信帧格式

### 数据帧（13 字节）

| 字段 | 长度 | 说明 |
| :--- | :---: | :--- |
| `Header` | 2 B | 固定帧头 `0xAA 0x55`（用于流式字节同步） |
| `Seq` | 1 B | 递增帧序号（0–255 循环，按连接去重） |
| `Length` | 1 B | Payload 长度（当前固定为 `8`） |
| `Payload` | 8 B | `Temp(1B)` + `Humi(1B)` + `Gas_ADC(2B, BE)` + `Alarm(1B)` + `Finger(1B)` + `HR(1B)` + `SpO2(1B)` |
| `Checksum` | 1 B | `(Seq + Length + sum(Payload)) & 0xFF` |

### ACK 帧（6 字节）

| 字段 | 长度 | 说明 |
| :--- | :---: | :--- |
| `Header` | 2 B | 固定帧头 `0xAA 0x55` |
| `Seq` | 1 B | 对应确认的数据帧序号 |
| `Length` | 1 B | 固定为 `1` |
| `ACK` | 1 B | 固定为 `0x06` |
| `Checksum` | 1 B | `(Seq + 1 + 0x06) & 0xFF` |

---

## 编译与验证状态

| 验证项 | 方法与覆盖内容 | 当前状态 |
| :--- | :--- | :---: |
| **Keil MDK-ARM 编译** | ARMCC V5.06u7 完整重编 `Project.uvprojx`：`0 Error(s), 0 Warning(s)`；Flash = `23,028 B`（Code `21082` + RO `1790` + RW `156`），RAM = `13,952 B`（RW `156` + ZI `13796`） | **编译通过** |
| **TCP 服务端流式解析与去重** | `python tests/test_server.py`（9 项单测：单帧、全位置拆包 1..12、多帧粘包、半帧+整帧、杂字节/错长/错校验重同步、重传帧去重与 ACK、255→0 回绕、重连重置、本地回环 Socket） | **离线通过** |
| **停等 ARQ 协议** | `gcc -std=c99 -Wall -Wextra -Werror tests/test_arq.c`（5 项单测：首次成功提前返回、丢 ACK 后重传成功且帧不变、1+3 共 4 次全失败、错序号/错校验/错长度 ACK 拒收、滴灌杂字节下 400 ms 总期限与 32 位回绕） | **离线通过** |
| **DHT11 异步状态机** | `gcc -std=c99 -Wall -Wextra -Werror -DDHT11_UNIT_TEST tests/test_dht11_fsm.c Hardware/DHT11.c`（3 项单测：完整 40-bit 状态迁移与 16 位定时器回绕、无响应超时与自动恢复、缺边沿与校验错误恢复） | **离线通过** |
| **硬件上板基础联调** | 实板运行验证：DHT11 异步状态机温湿度采集、MQ-135 采集、MAX30102 佩戴识别与心率/血氧估计值输出、ESP8266 连续上报与 ACK 确认（连续推进至 Seq 74）、服务端关闭重启后的断网自动重连 | **板上验证通过** |
| **定量时序与精度复核** | 100 Hz 有效样本计数与采样间隔抖动、长时间运行下的 FIFO/Ring Buffer 丢弃统计、逻辑分析仪波形抓取，以及血氧/心率与参考仪器的准确度对照 | **后续补充** |

---

## 目录结构

```text
├── User/
│   ├── main.c             # FreeRTOS 三层任务、ESP8266 初始化、ARQ 与诊断统计
│   ├── arq_protocol.h     # 停等 ARQ 帧构造、流式 ACK 校验与总期限重传逻辑
│   └── stm32f10x_it.c     # TIM2 / EXTI0 中断转发至 DHT11 异步状态机
├── Hardware/
│   ├── ring_buffer.h/.c   # SPSC 位掩码无锁环形缓冲区 (256 slots)
│   ├── MAX30102.h/.c      # I2C 驱动、100Hz 无平均 FIFO 配置与 Burst/溢出统计
│   ├── blood_algorithm.*  # 200 点滑动窗口 DC/AC 提取与 SpO2 / 心率估算
│   ├── DHT11.h/.c         # TIM2 + EXTI0 异步非阻塞 FSM 与 Seqlock 快照
│   ├── OLED.h/.c          # OLED 分屏状态显示
│   ├── usart2.h/.c        # ESP8266 串口收发驱动（总期限超时与单字节非阻塞读）
│   └── AD/Buzzer/Key/LED  # MQ-135 ADC 与外设交互驱动
├── FreeRTOS/              # FreeRTOS 内核源码与 FreeRTOSConfig.h
├── System/                # TIM4 微秒/毫秒延时（与 DHT11 的 TIM2 独立）
├── server/
│   └── server.py          # Python TCP 8088 服务端（按连接流式缓冲、重同步、去重与 ACK）
├── tests/
│   ├── test_server.py     # TCP 服务端离线单测与本地回环测试
│   ├── test_arq.c         # ARQ 协议与总期限超时离线 C 单测
│   └── test_dht11_fsm.c   # DHT11 异步状态机边沿/定时仿真 C 单测
├── Project.uvprojx        # Keil MDK-ARM 工程文件
└── assets/                # 硬件实物联调图
```

---

## 快速运行与离线测试

1. **运行离线测试**：
   ```bash
   python tests/test_server.py
   gcc -std=c99 -Wall -Wextra -Werror tests/test_arq.c -o test_arq && ./test_arq
   gcc -std=c99 -Wall -Wextra -Werror -DDHT11_UNIT_TEST tests/test_dht11_fsm.c Hardware/DHT11.c -o test_dht11_fsm && ./test_dht11_fsm
   ```
2. **启动上位机服务端**：
   ```bash
   python server/server.py
   ```
3. **编译与烧录下位机固件**：
   - 使用 Keil MDK-ARM 打开 `Project.uvprojx`，在 `User/main.c` 中修改 `WIFI_SSID`、`WIFI_PWD`、`SERVER_IP` 后编译烧录至 STM32F103C8T6。

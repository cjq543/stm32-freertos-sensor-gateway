#include "MAX30102.h"

/* 软件模拟 I2C 底层实现 (PB6=SCL, PB7=SDA) */
#define MAX_SCL_HIGH()  GPIO_SetBits(MAX30102_I2C_PORT, MAX30102_SCL_PIN)
#define MAX_SCL_LOW()   GPIO_ResetBits(MAX30102_I2C_PORT, MAX30102_SCL_PIN)
#define MAX_SDA_HIGH()  GPIO_SetBits(MAX30102_I2C_PORT, MAX30102_SDA_PIN)
#define MAX_SDA_LOW()   GPIO_ResetBits(MAX30102_I2C_PORT, MAX30102_SDA_PIN)
#define MAX_SDA_READ()  GPIO_ReadInputDataBit(MAX30102_I2C_PORT, MAX30102_SDA_PIN)

static void I2C_Delay(void)
{
    volatile uint8_t i = 12; // 72MHz 下产生约 1~2us 延时
    while (i--);
}

static void MAX_I2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(MAX30102_I2C_RCC, ENABLE);

    // 开漏输出，支持双向读写与外部/内部上拉
    GPIO_InitStructure.GPIO_Pin = MAX30102_SCL_PIN | MAX30102_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MAX30102_I2C_PORT, &GPIO_InitStructure);

    MAX_SCL_HIGH();
    MAX_SDA_HIGH();
}

static void I2C_Start(void)
{
    MAX_SDA_HIGH();
    MAX_SCL_HIGH();
    I2C_Delay();
    MAX_SDA_LOW();
    I2C_Delay();
    MAX_SCL_LOW();
    I2C_Delay();
}

static void I2C_Stop(void)
{
    MAX_SDA_LOW();
    MAX_SCL_HIGH();
    I2C_Delay();
    MAX_SDA_HIGH();
    I2C_Delay();
}

static void I2C_Ack(void)
{
    MAX_SDA_LOW();
    MAX_SCL_HIGH();
    I2C_Delay();
    MAX_SCL_LOW();
    I2C_Delay();
    MAX_SDA_HIGH();
}

static void I2C_NAck(void)
{
    MAX_SDA_HIGH();
    MAX_SCL_HIGH();
    I2C_Delay();
    MAX_SCL_LOW();
    I2C_Delay();
}

static uint8_t I2C_WaitAck(void)
{
    uint8_t timeout = 0;
    MAX_SDA_HIGH();
    I2C_Delay();
    MAX_SCL_HIGH();
    I2C_Delay();
    while (MAX_SDA_READ()) {
        timeout++;
        if (timeout > 200) {
            I2C_Stop();
            return 1; // 失败
        }
    }
    MAX_SCL_LOW();
    I2C_Delay();
    return 0; // 成功
}

static void I2C_SendByte(uint8_t byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++) {
        if (byte & 0x80) {
            MAX_SDA_HIGH();
        } else {
            MAX_SDA_LOW();
        }
        byte <<= 1;
        I2C_Delay();
        MAX_SCL_HIGH();
        I2C_Delay();
        MAX_SCL_LOW();
        I2C_Delay();
    }
}

static uint8_t I2C_ReadByte(uint8_t ack)
{
    uint8_t i, byte = 0;
    MAX_SDA_HIGH();
    for (i = 0; i < 8; i++) {
        byte <<= 1;
        MAX_SCL_HIGH();
        I2C_Delay();
        if (MAX_SDA_READ()) {
            byte |= 0x01;
        }
        MAX_SCL_LOW();
        I2C_Delay();
    }
    if (ack) {
        I2C_Ack();
    } else {
        I2C_NAck();
    }
    return byte;
}

/* 寄存器读写接口 */
static uint8_t MAX30102_WriteReg(uint8_t reg, uint8_t data)
{
    I2C_Start();
    I2C_SendByte(MAX30102_ADDR_WRITE);
    if (I2C_WaitAck()) return 1;

    I2C_SendByte(reg);
    if (I2C_WaitAck()) return 1;

    I2C_SendByte(data);
    if (I2C_WaitAck()) return 1;

    I2C_Stop();
    return 0;
}

static uint8_t MAX30102_ReadReg(uint8_t reg, uint8_t *data)
{
    I2C_Start();
    I2C_SendByte(MAX30102_ADDR_WRITE);
    if (I2C_WaitAck()) return 1;

    I2C_SendByte(reg);
    if (I2C_WaitAck()) return 1;

    I2C_Start();
    I2C_SendByte(MAX30102_ADDR_READ);
    if (I2C_WaitAck()) return 1;

    *data = I2C_ReadByte(0); // NACK
    I2C_Stop();
    return 0;
}

/* 芯片复位 */
void MAX30102_Reset(void)
{
    MAX30102_WriteReg(REG_MODE_CONFIG, 0x40); // Reset = 1
    // 等待复位完成
    volatile uint32_t delay = 100000;
    while (delay--);
}

/* 读取 Part ID (应返回 0x15) */
uint8_t MAX30102_ReadPartID(void)
{
    uint8_t id = 0;
    MAX30102_ReadReg(REG_PART_ID, &id);
    return id;
}

/* MAX30102 初始化 */
uint8_t MAX30102_Init(void)
{
    uint8_t id = 0;
    MAX_I2C_Init();

    // 检查器件是否存在
    id = MAX30102_ReadPartID();
    if (id != 0x15) {
        return 1; // 寻址失败或未连上
    }

    MAX30102_Reset();

    // 1. 中断使能：使能数据就绪 (A_FULL_EN / PPG_RDY_EN)
    MAX30102_WriteReg(REG_INTR_ENABLE_1, 0xC0);
    MAX30102_WriteReg(REG_INTR_ENABLE_2, 0x00);

    // 2. FIFO 配置：SMP_AVE[2:0]=001 (2采样平均), FIFO_ROLLOVER_EN=1, FIFO_A_FULL=15
    MAX30102_WriteReg(REG_FIFO_CONFIG, 0x3F);

    // 3. 模式配置：SpO2 模式 (Red + IR 开启，0x03)
    MAX30102_WriteReg(REG_MODE_CONFIG, 0x03);

    // 4. SpO2 参数：ADC量程 4096nA, 采样率 100Hz (0x01 << 2), 脉冲宽度 411us (18-bit 分辨率, 0x03)
    // 0x27: 0010 0111 -> ADC=4096nA, SR=100Hz, PW=411us
    MAX30102_WriteReg(REG_SPO2_CONFIG, 0x27);

    // 5. LED 电流驱动：Red 与 IR 设为 ~7.2mA (0x24)
    MAX30102_WriteReg(REG_LED1_PA, 0x24);
    MAX30102_WriteReg(REG_LED2_PA, 0x24);
    MAX30102_WriteReg(REG_PILOT_PA, 0x7F);

    // 6. 清空 FIFO 读写指针
    MAX30102_WriteReg(REG_FIFO_WR_PTR, 0x00);
    MAX30102_WriteReg(REG_OVF_COUNTER, 0x00);
    MAX30102_WriteReg(REG_FIFO_RD_PTR, 0x00);

    return 0; // 成功
}

/* 读取单次采样的 6 字节 (3 字节 Red + 3 字节 IR) */
uint8_t MAX30102_ReadFIFO(uint32_t *red, uint32_t *ir)
{
    uint8_t raw[6];
    uint8_t i;

    I2C_Start();
    I2C_SendByte(MAX30102_ADDR_WRITE);
    if (I2C_WaitAck()) return 1;

    I2C_SendByte(REG_FIFO_DATA);
    if (I2C_WaitAck()) return 1;

    I2C_Start();
    I2C_SendByte(MAX30102_ADDR_READ);
    if (I2C_WaitAck()) return 1;

    for (i = 0; i < 5; i++) {
        raw[i] = I2C_ReadByte(1); // ACK
    }
    raw[5] = I2C_ReadByte(0); // NACK 最后一个字节
    I2C_Stop();

    // 组装 18-bit 数据
    *red = ((uint32_t)raw[0] << 16 | (uint32_t)raw[1] << 8 | raw[2]) & 0x03FFFF;
    *ir  = ((uint32_t)raw[3] << 16 | (uint32_t)raw[4] << 8 | raw[5]) & 0x03FFFF;

    return 0;
}

#include "stm32f10x.h"

void Buzzer_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; // 推挽输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;        // PB0
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_ResetBits(GPIOB, GPIO_Pin_0); // 默认关闭（假设低电平关，若高电平关改为 SetBits）
}

void Buzzer_ON(void)
{
	GPIO_SetBits(GPIOB, GPIO_Pin_0);   // 输出高电平响
}

void Buzzer_OFF(void)
{
	GPIO_ResetBits(GPIOB, GPIO_Pin_0); // 输出低电平停
}

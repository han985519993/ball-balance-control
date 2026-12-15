#include "sys.h"
/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
官网：wheeltec.net
淘宝店铺：shop114407458.taobao.com 
速卖通: https://minibalance.aliexpress.com/store/4455017
版本：V1.0
修改时间：2024-11-14

Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com 
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version: V1.0
Update：2024-11-14
All rights reserved
***********************************************/

u16 adc_val;
float voltage;

int main(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	delay_init(72);
	
	ADC1_Init();
	uart_init(115200);
	ATD5984_Init();
	STEP_A_PWM_Init(7199, 6);
	MotorA_SetCurrentAngle(0.0f);
	
	delay_ms(1000);
	
	while(1)
	{
		MotorA_GotoAngle(90.0f);
		delay_ms(1000);
		MotorA_GotoAngle(180.0f);
		delay_ms(1000);
		MotorA_GotoAngle(0.0f);
		delay_ms(1000);
	}
}

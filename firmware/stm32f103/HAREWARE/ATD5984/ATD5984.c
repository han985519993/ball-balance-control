#include "ATD5984.h"

volatile uint32_t pulse_cnt = 0;
static volatile uint8_t motor_a_busy = 0;
static int32_t motor_a_position_pulses = 0;

static uint32_t MotorA_AngleToPulses(float angle)
{
	float abs_angle;
	
	abs_angle = (angle >= 0.0f) ? angle : -angle;
	return (uint32_t)(abs_angle / ANGLE_PER_PULS + 0.5f);
}

static void MotorA_Stop(void)
{
	TIM_CCxCmd(TIM8, TIM_Channel_3, TIM_CCx_Disable);
	TIM_Cmd(TIM8, DISABLE);
	motor_a_busy = 0;
}

void ATD5984_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = MOTOR_A_DIR_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MOTOR_A_DIR_PORT, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = MOTOR_A_SLEEP_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MOTOR_A_SLEEP_PORT, &GPIO_InitStructure);
	
	MotorA_SetDir(1);
	MotorA_SleepCtrl(1);
}

// TIM8 channel 3: PC8, motor A STEP pulse output
void STEP_A_PWM_Init(u16 arr, u16 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = MOTOR_A_STEP_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MOTOR_A_STEP_PORT, &GPIO_InitStructure);
	
	TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
	TIM_TimeBaseInitStructure.TIM_Period = arr;
	TIM_TimeBaseInitStructure.TIM_Prescaler = psc;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = 0;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM8, &TIM_TimeBaseInitStructure);
	
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = (arr + 1) / 2;
	
	TIM_OC3Init(TIM8, &TIM_OCInitStructure);
	TIM_OC3PreloadConfig(TIM8, TIM_OCPreload_Enable);
	TIM_CCxCmd(TIM8, TIM_Channel_3, TIM_CCx_Disable);
	
	TIM_ARRPreloadConfig(TIM8, ENABLE);
	TIM_CtrlPWMOutputs(TIM8, ENABLE);
	
	TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
	TIM_ITConfig(TIM8, TIM_IT_Update, ENABLE);
	
	NVIC_InitStructure.NVIC_IRQChannel = TIM8_UP_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_Cmd(TIM8, DISABLE);
}

void MotorA_SetDir(uint8_t dir)
{
	if (dir)
	{
		GPIO_SetBits(MOTOR_A_DIR_PORT, MOTOR_A_DIR_PIN);
	}
	else
	{
		GPIO_ResetBits(MOTOR_A_DIR_PORT, MOTOR_A_DIR_PIN);
	}
}

void MotorA_SleepCtrl(uint8_t en)
{
	if (en)
	{
		GPIO_SetBits(MOTOR_A_SLEEP_PORT, MOTOR_A_SLEEP_PIN);
	}
	else
	{
		GPIO_ResetBits(MOTOR_A_SLEEP_PORT, MOTOR_A_SLEEP_PIN);
	}
}

static void MotorA_MovePulses(int32_t pulses)
{
	uint32_t move_pulses;
	
	while (motor_a_busy);
	
	if (pulses == 0)
	{
		return;
	}
	
	if (pulses > 0)
	{
		MotorA_SetDir(1);
		move_pulses = (uint32_t)pulses;
	}
	else
	{
		MotorA_SetDir(0);
		move_pulses = (uint32_t)(-pulses);
	}
	
	pulse_cnt = move_pulses;
	motor_a_busy = 1;
	
	TIM_SetCounter(TIM8, 0);
	TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
	TIM_CCxCmd(TIM8, TIM_Channel_3, TIM_CCx_Enable);
	TIM_Cmd(TIM8, ENABLE);
	
	while (motor_a_busy);
	
	motor_a_position_pulses += pulses;
}

void MotorA_RunAngle(float angle)
{
	uint32_t pulses;
	
	pulses = MotorA_AngleToPulses(angle);
	if (pulses == 0)
	{
		return;
	}
	
	if (angle >= 0.0f)
	{
		MotorA_MovePulses((int32_t)pulses);
	}
	else
	{
		MotorA_MovePulses(-(int32_t)pulses);
	}
}

void MotorA_GotoAngle(float target_angle)
{
	int32_t target_pulses;
	int32_t delta_pulses;
	
	if (target_angle >= 0.0f)
	{
		target_pulses = (int32_t)MotorA_AngleToPulses(target_angle);
	}
	else
	{
		target_pulses = -(int32_t)MotorA_AngleToPulses(target_angle);
	}
	
	delta_pulses = target_pulses - motor_a_position_pulses;
	MotorA_MovePulses(delta_pulses);
}

void MotorA_SetCurrentAngle(float current_angle)
{
	while (motor_a_busy);
	
	if (current_angle >= 0.0f)
	{
		motor_a_position_pulses = (int32_t)MotorA_AngleToPulses(current_angle);
	}
	else
	{
		motor_a_position_pulses = -(int32_t)MotorA_AngleToPulses(current_angle);
	}
}

uint8_t MotorA_IsBusy(void)
{
	return motor_a_busy;
}

void TIM8_UP_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM8, TIM_IT_Update) != RESET)
	{
		TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
		
		if (pulse_cnt > 0)
		{
			pulse_cnt--;
		}
		
		if (pulse_cnt == 0)
		{
			MotorA_Stop();
		}
	}
}

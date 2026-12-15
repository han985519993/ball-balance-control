#ifndef __ATD5984_H
#define __ATD5984_H
#include "stm32f10x.h"

// Hardware pins: motor A only
#define MOTOR_A_SLEEP_PIN   GPIO_Pin_2
#define MOTOR_A_SLEEP_PORT  GPIOD
#define MOTOR_A_DIR_PIN     GPIO_Pin_13
#define MOTOR_A_DIR_PORT    GPIOC
#define MOTOR_A_STEP_PIN    GPIO_Pin_8
#define MOTOR_A_STEP_PORT   GPIOC

// 42 stepper motor, 1.8 degree per full step, driver set to 16 microsteps
#define STEP_ANGLE          1.8f
#define MICRO_STEP          16
#define ANGLE_PER_PULS      (STEP_ANGLE / MICRO_STEP)  // 0.1125 degree per pulse

void ATD5984_Init(void);
void STEP_A_PWM_Init(u16 arr, u16 psc);

void MotorA_SetDir(uint8_t dir);                  // dir: 1 forward, 0 reverse
void MotorA_SleepCtrl(uint8_t en);                // en: 1 wake, 0 sleep
void MotorA_RunAngle(float angle);                // relative movement angle
void MotorA_GotoAngle(float target_angle);        // go to target angle from software zero
void MotorA_SetCurrentAngle(float current_angle); // set software current angle
uint8_t MotorA_IsBusy(void);

extern volatile uint32_t pulse_cnt;

#endif

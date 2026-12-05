#ifndef PWM_SERVO_H
#define PWM_SERVO_H

#include "tim.h"
#include <stdint.h>

#define SERVO1_TIM      (&htim3)
#define SERVO1_CHANNEL  TIM_CHANNEL_1
#define SERVO2_TIM      (&htim3)
#define SERVO2_CHANNEL  TIM_CHANNEL_2

/*
 * TIM3_CH1=PA6, TIM3_CH2=PA7.
 * TIM3 is configured once by tim.c for 1 MHz counter / 20 ms period.
 * This module only preloads CCR, starts PWM and updates pulse widths.
 */
void PWM_Servo_Init(uint16_t servo1_initial_us, uint16_t servo2_initial_us);
void PWM_Servo_SetPulse(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t pulse_us);
void PWM_Servo_SetBoth(uint16_t servo1_us, uint16_t servo2_us);

#endif /* PWM_SERVO_H */

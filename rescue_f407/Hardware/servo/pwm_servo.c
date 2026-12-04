#include "pwm_servo.h"
#include "app_config.h"

static uint16_t clamp_pulse(uint16_t pulse_us)
{
    if (pulse_us < SERVO_SAFE_MIN_US) return SERVO_SAFE_MIN_US;
    if (pulse_us > SERVO_SAFE_MAX_US) return SERVO_SAFE_MAX_US;
    return pulse_us;
}

void PWM_Servo_SetPulse(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t pulse_us)
{
    __HAL_TIM_SET_COMPARE(htim, channel, clamp_pulse(pulse_us));
}

void PWM_Servo_SetBoth(uint16_t servo1_us, uint16_t servo2_us)
{
    /* Both channels have CCR preload enabled by HAL PWM configuration.
     * Prevent an update between writes; both become active on the same PWM period. */
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    uint32_t disabled=READ_BIT(htim3.Instance->CR1,TIM_CR1_UDIS);
    SET_BIT(htim3.Instance->CR1,TIM_CR1_UDIS);
    PWM_Servo_SetPulse(SERVO1_TIM, SERVO1_CHANNEL, servo1_us);
    PWM_Servo_SetPulse(SERVO2_TIM, SERVO2_CHANNEL, servo2_us);
    if (!disabled) CLEAR_BIT(htim3.Instance->CR1,TIM_CR1_UDIS);
    __set_PRIMASK(mask);
}

void PWM_Servo_Init(uint16_t servo1_initial_us, uint16_t servo2_initial_us)
{
    /* Load target CCR before PWM starts, avoiding a 1500 us startup jump. */
    PWM_Servo_SetBoth(servo1_initial_us, servo2_initial_us);

    if (HAL_TIM_PWM_Start(SERVO1_TIM, SERVO1_CHANNEL) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Start(SERVO2_TIM, SERVO2_CHANNEL) != HAL_OK) {
        Error_Handler();
    }
}

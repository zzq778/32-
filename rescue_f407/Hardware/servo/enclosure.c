#include "enclosure.h"
#include "pwm_servo.h"
#include "app_config.h"

static Enclosure_State g_state = ENCLOSURE_MOVING;
static uint8_t g_target = ENCLOSURE_UP;
static uint32_t g_start_ms = 0;

static void apply_target_pulse(uint8_t target)
{
    if (target == ENCLOSURE_UP) {
        PWM_Servo_SetBoth(SERVO1_UP_US, SERVO2_UP_US);
    } else {
        PWM_Servo_SetBoth(SERVO1_DOWN_US, SERVO2_DOWN_US);
    }
}

void Enclosure_Init(uint32_t now_ms)
{
    g_target = ENCLOSURE_UP;
    g_state = ENCLOSURE_MOVING;
    g_start_ms = now_ms;

    /* Preload UP before PWM output starts. */
    PWM_Servo_Init(SERVO1_UP_US, SERVO2_UP_US);
}

bool Enclosure_Request(uint8_t target, uint32_t now_ms)
{
    if (target > ENCLOSURE_DOWN) {
        return false;
    }

    if (g_state == ENCLOSURE_MOVING) {
        return false;
    }

    if ((uint8_t)g_state == target) {
        return true;
    }

    g_target = target;
    g_start_ms = now_ms;
    g_state = ENCLOSURE_MOVING;
    apply_target_pulse(target);
    return true;
}

void Enclosure_Tick(uint32_t now_ms)
{
    if (g_state != ENCLOSURE_MOVING) {
        return;
    }

    if ((uint32_t)(now_ms - g_start_ms) < ENCLOSURE_ACTION_TIME_MS) {
        return;
    }

    g_state = (g_target == ENCLOSURE_UP) ? ENCLOSURE_UP : ENCLOSURE_DOWN;
}

Enclosure_State Enclosure_GetState(void)
{
    return g_state;
}

uint8_t Enclosure_GetTarget(void)
{
    return g_target;
}

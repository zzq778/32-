/**
 * @file test_drivers.c
 * @brief 外设驱动自检实现。
 *
 * 顺序：OLED -> IMU660RA -> 舵机/围挡 -> X42S。
 * 除 OLED 外，各测试项失败不会中断后续测试；结果汇总为位掩码返回。
 */
#include "test_drivers.h"
#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "OLED.h"
#include "board_imu.h"
#include "pwm_servo.h"
#include "enclosure.h"
#include "app_config.h"
#include "X42S.h"

/* 1=真实驱动舵机做 UP->DOWN->UP；0=只启动 PWM，不动作。 */
#ifndef DRIVER_TEST_SERVO_MOVE
#define DRIVER_TEST_SERVO_MOVE 1
#endif

#define DRIVER_TEST_X42S_ADDR_A 1U
#define DRIVER_TEST_X42S_ADDR_B 2U

static OLED_HandleTypeDef s_oled;
static X42S_HandleTypeDef s_motor_a;
static X42S_HandleTypeDef s_motor_b;
static uint8_t s_oled_ready;

static void oled_line(uint8_t row, const char *text)
{
    char line[22];
    uint8_t i;

    if (s_oled_ready == 0U) {
        return;
    }
    for (i = 0U; (i < 21U) && (text[i] != '\0'); ++i) {
        line[i] = text[i];
    }
    while (i < 21U) {
        line[i++] = ' ';
    }
    line[21] = '\0';
    OLED_DrawString(&s_oled, 0, (int16_t)(row * 8U), line, 1U, OLED_WHITE);
    (void)OLED_Update(&s_oled);
}

static void oled_result(uint32_t result)
{
    static const char hex[] = "0123456789ABCDEF";
    char line[22];
    uint8_t i = 0U;

    if (s_oled_ready == 0U) {
        return;
    }
    line[i++] = 'R';
    line[i++] = 'E';
    line[i++] = 'S';
    line[i++] = ' ';
    line[i++] = '0';
    line[i++] = 'x';
    line[i++] = hex[(result >> 4) & 0xFU];
    line[i++] = hex[result & 0xFU];
    while (i < 21U) {
        line[i++] = ' ';
    }
    line[21] = '\0';
    OLED_DrawString(&s_oled, 0, 56, line, 1U, OLED_WHITE);
    (void)OLED_Update(&s_oled);
}

#if DRIVER_TEST_SERVO_MOVE
static uint8_t enclosure_wait_state(Enclosure_State wanted)
{
    uint32_t start = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - start) < (ENCLOSURE_ACTION_TIME_MS + 1000U)) {
        Enclosure_Tick(HAL_GetTick());
        if (Enclosure_GetState() == wanted) {
            return 1U;
        }
        HAL_Delay(10U);
    }
    return 0U;
}
#endif

static uint8_t x42s_probe(X42S_HandleTypeDef *dev, uint8_t address)
{
    X42S_VersionTypeDef version;

    if (X42S_Init(dev, &huart2, address) != X42S_OK) {
        return 0U;
    }
    return (X42S_ReadVersion(dev, &version) == X42S_OK) ? 1U : 0U;
}

uint32_t DriverTest_Run(void)
{
    uint32_t result = 0U;
    uint8_t servo_ok = 0U;
    uint8_t x42s_ok = 0U;

    /* 1. OLED：既是测试项，也是本次自检的显示终端。 */
    s_oled_ready = (OLED_Init(&s_oled) == OLED_OK) ? 1U : 0U;
    if (s_oled_ready != 0U) {
        result |= DRV_TEST_OLED_OK;
        OLED_Fill(&s_oled, OLED_BLACK);
        oled_line(0U, "Driver test");
        oled_line(1U, "OLED    : OK");
    }

    /* 2. IMU660RA：通过主程序使用的驱动验证首份采样。 */
    BoardImuSample sample;
    uint32_t imu_started = HAL_GetTick();
    BoardImu_Init(imu_started);
    while (HAL_GetTick() - imu_started < 2500U) {
        BoardImu_Tick(HAL_GetTick());
        if (BoardImu_Take(&sample)) {
            result |= DRV_TEST_IMU_OK;
            break;
        }
        HAL_Delay(1U);
    }
    oled_line(2U, ((result & DRV_TEST_IMU_OK) != 0U) ? "IMU660RA: OK" : "IMU660RA: FAIL");

    /* 3. 舵机/围挡：真实动作 UP -> DOWN -> UP。 */
#if DRIVER_TEST_SERVO_MOVE
    Enclosure_Init(HAL_GetTick());
    servo_ok = enclosure_wait_state(ENCLOSURE_UP);
    if (servo_ok != 0U) {
        if (Enclosure_Request(ENCLOSURE_DOWN, HAL_GetTick()) != 0U) {
            servo_ok = enclosure_wait_state(ENCLOSURE_DOWN);
        } else {
            servo_ok = 0U;
        }
    }
    if (servo_ok != 0U) {
        if (Enclosure_Request(ENCLOSURE_UP, HAL_GetTick()) != 0U) {
            servo_ok = enclosure_wait_state(ENCLOSURE_UP);
        } else {
            servo_ok = 0U;
        }
    }
#else
    PWM_Servo_Init(SERVO1_UP_US, SERVO2_UP_US);
    servo_ok = 1U;
#endif
    if (servo_ok != 0U) {
        result |= DRV_TEST_SERVO_OK;
    }
    oled_line(3U, (servo_ok != 0U) ? "SERVO   : OK" : "SERVO   : FAIL");

    /* 4. X42S：只读版本，不运动。地址 1/2 任一应答即通过。 */
    x42s_ok = x42s_probe(&s_motor_a, DRIVER_TEST_X42S_ADDR_A);
    if (x42s_ok == 0U) {
        x42s_ok = x42s_probe(&s_motor_b, DRIVER_TEST_X42S_ADDR_B);
    }
    if (x42s_ok != 0U) {
        result |= DRV_TEST_X42S_OK;
    }
    oled_line(4U, (x42s_ok != 0U) ? "X42S    : OK" : "X42S    : NO");

    /* 5. USART3 已交给 comm 的视觉接收，本自检不再占用。 */


    oled_result(result);
    return result;
}

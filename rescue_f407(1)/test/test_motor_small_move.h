/**
 * @file test_motor_small_move.h
 * @brief 电机短距离移动自检（仅测试构建使用，单次 ≤3 cm）。
 *
 * 流程：逐轮使能 → 两轮低速前进 → 编码器角度到阈值或超时即停 →
 * 显式停止并失能。任何一步失败都停车并停在 FINISH，不会反复动作。
 *
 * 用法（测试入口）：
 *   TestMotorSmallMove_Init(HAL_GetTick());
 *   while (1) TestMotorSmallMove_Tick(HAL_GetTick());
 *
 * 调用前提：HAL_Init、系统时钟、MX_GPIO_Init、MX_USART2_UART_Init 已执行；
 * 不初始化 TIM3/舵机，因此本测试不会动围挡。
 */
#ifndef TEST_MOTOR_SMALL_MOVE_H
#define TEST_MOTOR_SMALL_MOVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define TEST_MOTOR_MOVE_MAGIC 0x4D4F5631U /* "MOV1" */

typedef struct {
    uint32_t magic;
    uint32_t loops;
    uint32_t now_ms;
    uint32_t state;
    uint32_t stop_reason;
    uint32_t enable_retries;
    uint32_t elapsed_ms;
    float deg[2];
    float delta[2];
    float distance_mm;
    uint8_t feedback_ok;
    uint8_t enabled;
    uint8_t enable_failed;
} TestMotorSmallMoveTelemetry;

extern volatile TestMotorSmallMoveTelemetry g_test_motor_small_move;

void TestMotorSmallMove_Init(uint32_t now_ms);
void TestMotorSmallMove_Tick(uint32_t now_ms);

#ifdef __cplusplus
}
#endif
#endif /* TEST_MOTOR_SMALL_MOVE_H */

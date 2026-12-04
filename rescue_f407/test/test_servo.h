/**
 * @file test_servo.h
 * @brief 围挡舵机非阻塞台架序列（仅测试构建使用）。
 *
 * 本模块属于 test/，生产 main.c 不包含任何 TestServo_* 调用。
 * 只在 BUILD_TESTS=ON 的测试构建中编译。
 *
 * 用法（测试入口）：
 *
 *   Enclosure_Init(HAL_GetTick());   // 生产初始化仍然负责上电 UP
 *   TestServo_Init(HAL_GetTick());
 *   while (1) {
 *       uint32_t now = HAL_GetTick();
 *       Enclosure_Tick(now);         // 必须继续推进生产状态机
 *       TestServo_Step(now);
 *   }
 *
 * 序列：上电等 3.5 s（UP 稳定）-> 请求 DOWN -> 到位后保持 2 s ->
 *       请求 UP -> 到位后完成。全程非阻塞，不使用 HAL_Delay。
 */
#ifndef TEST_SERVO_H
#define TEST_SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief 复位台架序列，记录起始时刻。
 * @param now_ms 当前 HAL_GetTick()。
 *
 * 调用前提：Enclosure_Init() 已执行，围挡正在向上电 UP 动作。
 */
void TestServo_Init(uint32_t now_ms);

/**
 * @brief 推进一步台架序列，必须周期性调用。
 * @param now_ms 当前 HAL_GetTick()。
 *
 * 调用者仍需每轮调用 Enclosure_Tick(now_ms)；本函数只发请求和观察状态，
 * 不推进围挡计时。
 */
void TestServo_Step(uint32_t now_ms);

/**
 * @brief 序列是否已经完成（UP -> DOWN -> UP 全部到位）。
 * @return 1=完成，0=进行中。
 */
uint8_t TestServo_Done(void);

#ifdef __cplusplus
}
#endif
#endif /* TEST_SERVO_H */

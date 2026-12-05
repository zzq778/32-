/**
 * @file test_motor_broadcast.h
 * @brief X42S 两轮广播控制非阻塞台架测试（仅测试构建使用）。
 *
 * 依据手册 5.3.1 多电机命令：
 *
 *   00 AA <总字节数高> <总字节数低> <各电机命令...> 6B
 *
 * 运动命令默认只有地址 1 电机回 4 B 确认帧，地址 2 执行但不回包。
 *
 * 本模块属于 test/，生产 main.c 不引用。默认只做：
 *   广播停止 -> 广播使能 -> 广播停止 -> 广播失能
 * 不转电机。把 TEST_MOTOR_BROADCAST_MOVE 改成 1 才会插入
 * 20 RPM / 300 ms 低速广播速度段（65 mm 轮径约 15.6 mm）。
 *
 * 用法（测试入口，BUILD_TESTS=ON）：
 *
 *   TestMotorBroadcast_Init(HAL_GetTick());
 *   while (!TestMotorBroadcast_Done()) {
 *       TestMotorBroadcast_Step(HAL_GetTick());
 *   }
 *
 * 调用前提：HAL_Init、系统时钟、MX_USART2_UART_Init() 已执行。
 */
#ifndef TEST_MOTOR_BROADCAST_H
#define TEST_MOTOR_BROADCAST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 默认 0：只验证广播停止/使能/失能，不转电机。
 * 改 1：插入 20 RPM / 300 ms 广播速度段，然后自动广播停止。
 * 改成 1 前必须把轮子架空或确认前方 3 cm 内无障碍。 */
#ifndef TEST_MOTOR_BROADCAST_MOVE
#define TEST_MOTOR_BROADCAST_MOVE 0
#endif

#define TEST_MOTOR_BC_STOP_OK        (1U << 0)
#define TEST_MOTOR_BC_ENABLE_OK      (1U << 1)
#define TEST_MOTOR_BC_SPEED_OK       (1U << 2)
#define TEST_MOTOR_BC_FINAL_STOP_OK  (1U << 3)
#define TEST_MOTOR_BC_DISABLE_OK     (1U << 4)

/**
 * @brief 复位广播测试状态。
 * @param now_ms 当前 HAL_GetTick()。
 */
void TestMotorBroadcast_Init(uint32_t now_ms);

/**
 * @brief 推进一步广播测试状态机，必须周期性调用。
 * @param now_ms 当前 HAL_GetTick()。
 */
void TestMotorBroadcast_Step(uint32_t now_ms);

/**
 * @brief 测试是否完成。
 * @return 1=完成，0=进行中。
 */
uint8_t TestMotorBroadcast_Done(void);

/**
 * @brief 测试结果位掩码。
 * @return TEST_MOTOR_BC_* 的组合。
 */
uint8_t TestMotorBroadcast_Result(void);

#ifdef __cplusplus
}
#endif
#endif /* TEST_MOTOR_BROADCAST_H */

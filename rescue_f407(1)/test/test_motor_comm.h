/**
 * @file test_motor_comm.h
 * @brief USART2 电机总线非阻塞探测（仅测试构建使用）。
 *
 * 只发送 X42S 版本查询（0x1F），不发送使能/速度/停止命令，不会转动电机。
 * 本模块属于 test/，生产 main.c 不包含任何 TestMotorComm_* 调用。
 *
 * 用法（测试入口，BUILD_TESTS=ON）：
 *
 *   TestMotorComm_Init(HAL_GetTick());
 *   while (1) {
 *       TestMotorComm_Step(HAL_GetTick());
 *       if (TestMotorComm_Done()) { break; }
 *   }
 *
 * 调用前提：HAL_Init、系统时钟、MX_USART2_UART_Init() 已执行。
 */
#ifndef TEST_MOTOR_COMM_H
#define TEST_MOTOR_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define TEST_MOTOR_ADDR1_OK   (1U << 0)
#define TEST_MOTOR_ADDR2_OK   (1U << 1)

/**
 * @brief 复位探测状态并清理 USART2 残留事务。
 * @param now_ms 当前 HAL_GetTick()。
 */
void TestMotorComm_Init(uint32_t now_ms);

/**
 * @brief 推进一步探测状态机，必须周期性调用。
 * @param now_ms 当前 HAL_GetTick()。
 */
void TestMotorComm_Step(uint32_t now_ms);

/**
 * @brief 探测是否完成（地址 1、2 都已完成或超时）。
 * @return 1=完成，0=进行中。
 */
uint8_t TestMotorComm_Done(void);

/**
 * @brief 探测结果位掩码。
 * @return TEST_MOTOR_ADDR1_OK / TEST_MOTOR_ADDR2_OK 的组合。
 */
uint8_t TestMotorComm_Result(void);

#ifdef __cplusplus
}
#endif
#endif /* TEST_MOTOR_COMM_H */

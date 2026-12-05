/**
 * @file test_drivers.h
 * @brief 外设驱动自检入口。
 *
 * 用法：在 main.c 的 USER CODE 区域初始化完 MX_* 后调用一次：
 *
 *   #include "test_drivers.h"
 *   uint32_t drv_result = DriverTest_Run();
 *   (void)drv_result;
 *
 * 测试项：OLED(I2C2)、IMU660RA(I2C1)、舵机/围挡(TIM3)、X42S(USART2)。
 * USART3 归 comm 的视觉接收，本自检不再占用。
 */
#ifndef TEST_DRIVERS_H
#define TEST_DRIVERS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* DriverTest_Run() 返回值位定义。 */
#define DRV_TEST_OLED_OK    (1UL << 0)
#define DRV_TEST_IMU_OK     (1UL << 1)
#define DRV_TEST_SERVO_OK   (1UL << 2)
#define DRV_TEST_X42S_OK    (1UL << 3)
#define DRV_TEST_NANO_OK    (1UL << 4) /* 保留位：USART3 归 comm，未启用 */
#define DRV_TEST_ALL_OK     (DRV_TEST_OLED_OK | DRV_TEST_IMU_OK | DRV_TEST_SERVO_OK | \
                             DRV_TEST_X42S_OK)

/**
 * @brief 依次自检全部驱动。
 *
 * 调用前提：HAL_Init、SystemClock_Config 以及 MX_GPIO/I2C1/I2C2/TIM3/USART2/
 * USART3 初始化都已执行。函数为阻塞式，只应在启动阶段调用一次。
 *
 * 结果同时显示在 OLED（若 OLED 正常），并作为 DRV_TEST_* 位掩码返回。
 *
 * 注意：
 * - 会真实驱动 PA6/PA7 两路舵机做 UP->DOWN->UP 动作，请确认机构安全。
 * - X42S 只读取版本/状态，不发送任何运动命令。
 * - USART3 不参与本自检；comm.c 会以单字节中断接收接管该串口。
 */
uint32_t DriverTest_Run(void);

#ifdef __cplusplus
}
#endif
#endif /* TEST_DRIVERS_H */

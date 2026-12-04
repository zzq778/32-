#ifndef BOARD_WHEELS_H
#define BOARD_WHEELS_H
#include <stdint.h>
/* 左轮地址1，右轮地址2。速度单位 mm/s；Set 只更新期望值，不等待电机回包。
 * 使能/变速前先发 FE 98 显式停止；零目标只发停止，不发 F6 0 RPM。
 * 使能逐轮单独发 F3 AB，确保地址1和地址2都回包；广播运动命令默认只有
 * 地址1回包，不能用来确认右轮。
 * 电机须预先设为 115200 UART / Receive 应答模式。 */
void BoardWheels_Init(void);
void BoardWheels_Enable(uint8_t enabled);
/* 只有两轮使能回包都有效且目标为使能时返回1；任一轮失败返回0。 */
uint8_t BoardWheels_Enabled(void);
uint8_t BoardWheels_EnableFailed(void);
void BoardWheels_Set(float left_mm_s, float right_mm_s);
void BoardWheels_Tick(uint32_t now_ms);
/* 返回最近读到的累计角度，单位度；只在两轮都更新过后返回1。 */
uint8_t BoardWheels_Feedback(float degrees[2], uint32_t rx_ms[2]);
#endif

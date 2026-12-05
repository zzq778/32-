#ifndef MOTION_H
#define MOTION_H
#include <stdint.h>
#include "pose.h"

typedef enum { MOTION_IDLE, MOTION_RUNNING, MOTION_DONE, MOTION_BLOCKED } MotionResult;
/* 动作状态仅在模块内保存；决策调用命令函数，再周期读取结果。 */
void Motion_Init(void);
void Motion_Stop(void);
/* 每次新命令替换上一动作；有符号距离/转角给方向，速度给幅值。
 * 速度单位 mm/s，转速单位 rad/s；now_ms 使用 HAL tick。 */
void Motion_Distance(float signed_mm, float speed_mm_s, uint32_t now_ms);
/* 减速带专用：不依赖暂时弃用的轮里程，按标定时间直行。 */
void Motion_Timed(float speed_mm_s, uint32_t duration_ms);
/* 转向方向由 signed_rad 决定；rate_rad_s 可为负，内部只取其大小。 */
void Motion_Turn(float signed_rad, float rate_rad_s, uint32_t now_ms);
/* Turn with a custom heading gain and a minimum budget after wheel enable. */
void Motion_TurnTuned(float signed_rad, float rate_rad_s, float heading_gain,
                      uint32_t min_budget_ms, uint32_t now_ms);
/* 到指定坐标，不包含最终朝向；需要朝向时再发 Motion_Turn。 */
void Motion_Point(float x_mm, float y_mm, float speed_mm_s, uint32_t now_ms);
/* 围挡没有反馈：请求成功返回1，PWM 发出后等驱动的2.5秒计时状态。 */
uint8_t Motion_Enclosure(uint8_t target, uint32_t now_ms);
MotionResult Motion_GetResult(void);
/* 主循环调用；推进当前动作，发送轮速，更新结果，始终立即返回。 */
void Motion_Tick(uint32_t now_ms);
#endif

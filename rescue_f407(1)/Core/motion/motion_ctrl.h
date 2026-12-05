#ifndef MOTION_CTRL_H
#define MOTION_CTRL_H

#include <stdint.h>

/* 零世界坐标运动控制层：
 * 支持定距、定角、连续速度(MoveVel)与围爪开合；
 * detect_stall 开关允许开局与投放关闭堵转打断，搜索/逼近/回家开启 L1 实时堵转保护。 */

typedef enum {
    CLAW_OPEN = 0,   /* 围爪打开（对应底层 ENCLOSURE_UP） */
    CLAW_CLOSE = 1   /* 围爪闭合（对应底层 ENCLOSURE_DOWN） */
} ClawTarget;

typedef enum {
    MCTRL_IDLE = 0,
    MCTRL_RUNNING,
    MCTRL_DONE,
    MCTRL_STALLED
} MotionCtrlResult;

void MotionCtrl_Init(void);
void MotionCtrl_Stop(uint32_t now_ms);

/* 定距直行/倒车（依赖编码器相对里程 + IMU 航向保持）。 */
void MotionCtrl_Distance(float signed_mm, float speed_mm_s,
                         uint8_t detect_stall, uint32_t now_ms);

/* 原地转角（依赖 IMU 连续航向角，支持多圈如 6*pi）。 */
void MotionCtrl_Turn(float signed_rad, float rate_rad_s, float gain,
                     uint8_t detect_stall, uint32_t now_ms);

/* 连续速度闭环（供 16FPS 视觉平滑追踪物块或安置区，不走走停停）。 */
void MotionCtrl_Vel(float v_mm_s, float omega_rad_s,
                    uint8_t detect_stall, uint32_t now_ms);

/* 围爪开合：返回 1 表示舵机受理，0 表示舵机忙（需下周期重试）。 */
uint8_t MotionCtrl_Claw(ClawTarget target, uint32_t now_ms);
uint8_t MotionCtrl_ClawIsOpen(void);
uint8_t MotionCtrl_ClawIsClosed(void);

MotionCtrlResult MotionCtrl_GetResult(void);
void MotionCtrl_Tick(uint32_t now_ms);

#endif /* MOTION_CTRL_H */

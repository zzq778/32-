#ifndef STARTUP_H
#define STARTUP_H
#include <stdint.h>
#include "pose.h"
/* 出生位姿编号按旧基线 1～8；己方上/下侧由 field_config 的 FIELD_OWN_SIDE 决定。
 * START_POSE_ID 只是默认值；现场随机抽签时改 g_start_pose_id 初值，
 * 或在 Startup_Init 之前调用 Startup_SetPoseId()。 */
#define START_POSE_ID 2U
#define START_POSE_COUNT 8U
extern uint8_t g_start_pose_id;
void Startup_SetPoseId(uint8_t pose_id);
uint8_t Startup_GetPoseId(void);
/* 校零后朝中心转向、驶入推散起始位置。 */
void Startup_Init(uint32_t now_ms);
void Startup_Step(uint32_t now_ms);
uint8_t Startup_Done(void);
uint8_t Startup_Blocked(void);
uint8_t Startup_Stationary(void);
uint8_t Startup_Bumps(void);
#endif

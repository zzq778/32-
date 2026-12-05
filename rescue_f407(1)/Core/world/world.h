#ifndef WORLD_H
#define WORLD_H
#include "pose.h"
#define WORLD_STALE_MS 500U
/* 类别沿用视觉协议：0普通、1核心、2伤员、3危险；4物资区、5伤员区。 */
typedef enum { WORLD_NO_FRAME, WORLD_READY, WORLD_STALE, WORLD_FAULT, WORLD_NO_POSE } WorldStatus;
typedef struct {
    uint8_t type;
    Pose body;  /* 发布时刻车体原点：X前、Y左，毫米；当前目标朝向不参与计算。 */
    Pose field; /* 场地中心原点，X正向为零航向；毫米；theta_rad 随参考位姿，不代表目标朝向。 */
} WorldTarget;
typedef struct {
    WorldStatus status;
    uint32_t generation, rx_ms;
    Pose reference; /* 本帧转换使用的、包含同帧定位纠偏的发布时刻位姿估计。 */
    Pose own_zones[2]; /* 固定场地位姿：[0]物资区、[1]伤员区，不因漏检清空。 */
    WorldTarget blocks[COMM_MAX_TARGETS], zones[COMM_MAX_TARGETS];
    uint8_t block_count, zone_count;
} WorldSnapshot;
/* 不维护ID；下标/指针只用于当前快照，调用方不跨帧保存目标引用。
 * 视觉须已补偿到车体原点；rx_ms是通信发布时间，不是曝光时间。
 * 定位和世界模型必须共用同一份己方安置区配置。 */
void World_Init(const Pose own_zones[2]);
/* 主循环在Pose_Step之后调用；无帧传NULL，仍推进过期状态。
 * 结构有效但定位参考尚未建立时保留同一帧，下一轮重试；
 * 顺序仍应保持Pose_Step在前，重试只是顺序错误的防护。
 * 只有WORLD_READY允许选择新动作；其他状态的场地目标不得消费。 */
void World_Step(uint32_t now_ms, const CommVisionFrame *vision);
const WorldSnapshot *World_Get(void);
Pose World_BodyToField(Pose reference, Pose body);
Pose World_FieldToBody(Pose reference, Pose field);
#endif

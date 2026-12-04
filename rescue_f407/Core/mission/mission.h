#ifndef MISSION_H
#define MISSION_H

#include <stdint.h>

/* 零世界坐标 6 状态任务机（保留 8 出生点开局定距定角进场）：
 * S_BOOT_OPEN -> S_SEARCH -> S_APPROACH -> S_RETURN -> S_DELIVER -> S_SEARCH
 * 非开局/非投放阶段发生 L1 堵转时经 S_UNSTICK 脱困返回。 */

#define MISSION_START_POSE_COUNT 8U
#define MISSION_DEFAULT_START_POSE_ID 2U
#define MISSION_STATUS_MAGIC 0x4D534E32U /* 'MSN2' */

typedef enum {
    MISSION_BOOT_OPEN = 0,
    MISSION_SEARCH,
    MISSION_APPROACH,
    MISSION_RETURN,
    MISSION_DELIVER,
    MISSION_UNSTICK
} MissionStateId;

typedef enum {
    CARGO_NONE = 0,
    CARGO_SUPPLY,
    CARGO_CASUALTY
} CargoMode;

typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t substate;
    uint32_t now_ms;
    uint32_t unlocked;
    uint32_t holding_cargo;
    uint32_t cargo_mode;
    uint32_t target_type;
    uint32_t capture_count;
    uint32_t deliver_count;
    uint32_t normal_delivered;
    uint32_t unstick_count;
    uint32_t pocket_reject_count;
    uint32_t blue_avoid_count;
} MissionStatus;

/* 现场抽签出生点 1..8（仅用于开局进场相对转角/距离，开局后不再用世界坐标）。 */
extern uint8_t g_mission_start_pose_id;
void Mission_SetStartPoseId(uint8_t pose_id);
uint8_t Mission_GetStartPoseId(void);

void Mission_Init(uint32_t now_ms);
void Mission_Step(uint32_t now_ms);

/* 1 = 正在开局静止校零（传给 LocalOdom_Step）。 */
uint8_t Mission_IsCalibrating(void);

extern MissionStatus g_mission_status;
const MissionStatus *Mission_GetStatus(void);

#endif /* MISSION_H */

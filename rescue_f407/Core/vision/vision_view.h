#ifndef VISION_VIEW_H
#define VISION_VIEW_H

#include <stdint.h>
#include "comm_nano.h"

/* 纯车体系相对视觉感知筛选层（零世界坐标）：
 * - 不对候选目标做蓝块安全半径过滤（允许抓旁边有蓝块的合法块）
 * - 自动剔除当前帧中已位于可见己方安置区内的物块
 * - 落围爪前对“围爪口内部”做严格比赛规则安检（防扣蓝块/未解锁黑橙/伤员混载/超3块）
 * - 回家途中提供正前挡路蓝块绕让方向与子区入口法线预对准点 */

#define VISION_VIEW_MAX_AGE_MS 500U

typedef struct {
    uint8_t type;       /* 0绿 1黑 2橙 */
    float x_mm;         /* 车体系前向(mm) */
    float y_mm;         /* 车体系左向(mm) */
    float range_mm;
    float bearing_rad;  /* atan2(y, x) */
    float score;
} VisionBlock;

typedef struct {
    uint8_t type;       /* 4物资 5伤员 */
    float x_mm;         /* 子区中心 x(mm) */
    float y_mm;         /* 子区中心 y(mm) */
    float yaw_rad;      /* 场内指向区内的法线角(rad) */
    float range_mm;
    float bearing_rad;
    float pre_x_mm;     /* 入口前侧预对准点 x(mm) */
    float pre_y_mm;     /* 入口前侧预对准点 y(mm) */
} VisionZone;

typedef enum {
    POCKET_OK = 0,
    POCKET_REJECT_DANGER,   /* 爪口内存在浅蓝危险块 */
    POCKET_REJECT_RULE      /* 违反解锁/伤员单运/物资上限3块规则 */
} PocketCheckResult;

/* 获取新鲜有效视觉帧（年龄 < 500ms 且非 0xFF 故障帧）；失败返回 NULL。 */
const CommVisionFrame *VisionView_FreshFrame(uint32_t now_ms);

/* 若当前帧看到己方子区(4/5)，刷新 IMU 回家方向记忆。 */
void VisionView_UpdateHomeMemory(const CommVisionFrame *frame, uint32_t now_ms);

/* 按比赛规则与价值+孤立度打分选出最优合法块（不设蓝块周边硬过滤）。
 * 若 has_ban=1，则临时跳过落在 IMU 拒抓扇区(ban_rel_rad ± 35°)内的目标，防止原地死磕同一群。 */
uint8_t VisionView_SelectBlockEx(const CommVisionFrame *frame, uint8_t unlocked,
                                 uint8_t has_ban, float ban_rel_rad,
                                 VisionBlock *out);

/* 兼容旧接口（无扇区拉黑）。 */
uint8_t VisionView_SelectBlock(const CommVisionFrame *frame, uint8_t unlocked,
                               VisionBlock *out);

/* 持续追踪已锁定目标（按同类别就近关联，防止在两个块间跳变）。 */
uint8_t VisionView_TrackBlock(const CommVisionFrame *frame, uint8_t target_type,
                              float ref_x_mm, float ref_y_mm, VisionBlock *out);

/* 闭合围爪前检查物理爪口内部(x∈[60,155], |y|<=65mm)的物块组合是否合规。 */
PocketCheckResult VisionView_CheckClawPocket(const CommVisionFrame *frame,
                                             uint8_t target_type,
                                             uint8_t unlocked,
                                             uint8_t *out_count);

/* 逼近途中(目标在 x∈[175,420]mm 视野清晰区)前瞻检查：
 * 目标前方通道或未来正六边形落爪包络内是否存在蓝块或违规混杂块，避免滑出画面下沿后误扣。 */
PocketCheckResult VisionView_CheckApproachHazard(const CommVisionFrame *frame,
                                                 uint8_t target_type,
                                                 float target_x_mm,
                                                 float target_y_mm,
                                                 uint8_t unlocked);

/* 回家/投放途中检查闭合正六边形围爪内部是否混入了浅蓝危险块(type 3)。 */
uint8_t VisionView_BlueInClaw(const CommVisionFrame *frame);

/* 回家途中检查车头正前方是否有障碍块挡路(蓝块始终避让；未解锁避让黑/橙；运伤员避让物资)：
 * 返回 +1 建议左绕，-1 建议右绕，0 畅通。 */
int8_t VisionView_FrontObstacleAvoid(const CommVisionFrame *frame,
                                     uint8_t unlocked, uint8_t is_casualty);

/* 兼容旧接口：仅检查正前方蓝块挡路。 */
int8_t VisionView_BlueBlockingFront(const CommVisionFrame *frame);

/* 查找己方目标子区（4物资或5伤员，兼容6/7别名），并解算入口前侧预对准点。 */
uint8_t VisionView_FindZone(const CommVisionFrame *frame, uint8_t want_zone_type,
                            float pre_offset_mm, VisionZone *out);

#endif /* VISION_VIEW_H */

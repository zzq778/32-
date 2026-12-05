#ifndef DECISION_H
#define DECISION_H

#include <stdint.h>
#include "pose.h"

/* 最简决策机：开局交棒 → 原地扫描 → 单块围取 → 投放 → 后退/转身 → 搜索。
 * 没有 STOP/EXIT 终态；所有失败路径回到搜索或继续投放重试。
 *
 * 本模块只调用 Pose/视觉通信/Motion/Field/Startup 的公开接口，不把状态机
 * 细节放到 main 或其他目录。私有辅助函数全部在 decision.c。 */

#define DECISION_STATUS_MAGIC 0x44454331U /* 'DEC1' */

typedef enum {
    DECISION_WAIT_STARTUP = 0,
    DECISION_SEARCH_SCAN = 2, /* 保留调试状态编号 */
    DECISION_CAPTURE_GO,
    DECISION_CAPTURE_ALIGN,
    DECISION_CAPTURE_SETTLE,
    DECISION_CAPTURE_LOWER,
    DECISION_DELIVER_GO,
    DECISION_DELIVER_ALIGN,
    DECISION_DELIVER_SETTLE,
    DECISION_DELIVER_RAISE,
    DECISION_DELIVER_REVERSE,
    DECISION_DELIVER_TURN,
    DECISION_DELIVER_RETRY,
    DECISION_DELIVER_BACKOFF,
    DECISION_RECOVER,

    /* 新增：开局推散 */
    DECISION_SPREAD_CHECK,
    DECISION_SPREAD_SWEEP = 18, /* 保留调试状态编号 */
} DecisionStateId;

typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t active;
    uint32_t now_ms;
    uint32_t reserved; /* 保留调试快照字段偏移。 */
    uint32_t recover_count;
    uint32_t capture_count;
    uint32_t deliver_count;
    uint32_t normal_delivered;
    uint32_t unlocked;
    uint32_t holding_cargo;
    uint32_t target_type;
    uint32_t last_result;
    uint32_t deliver_retries;
    Pose target_field;
    Pose capture_stop;
    Pose drop_pose;
    float capture_heading; /* 当前目标相对车头的角度，左正。 */
} DecisionStatus;

/* 在 Startup_Init/Pose_Init 之后调用一次。 */
void Decision_Init(uint32_t now_ms);

/* 主循环每轮调用；自身不等待、不阻塞。 */
void Decision_Step(uint32_t now_ms);

/* 1=决策已接管，main 应停止再调用 Startup_Step。 */
uint8_t Decision_Active(void);

/* 只读调试快照，用于 OLED/ST-Link/主机测试。 */
extern DecisionStatus g_decision_status;
const DecisionStatus *Decision_GetStatus(void);

#endif /* DECISION_H */

#include "vision_view.h"
#include "local_odom.h"
#include <math.h>
#include <stddef.h>

/* 闭合围爪精确正六边形几何：边长 68mm，齿轮顶点贴车头 x=76mm，中心(144,0)，前尖212mm。
 * 爪口安检按正六边形外扩半块宽(a_eff = 68 + 18 = 86mm)解析判定，严防蓝块/违规块被扫入。 */
#define CLAW_HEX_CENTER_X_MM 144.0f
#define CLAW_HEX_CHECK_SIDE_MM 86.0f
#define SQRT3_F 1.7320508f

/* 回家防顶障碍块正前方走廊（闭合爪尖至 212mm，提前到 500mm 侦测避让） */
#define BLUE_BLOCK_X_MIN_MM 150.0f
#define BLUE_BLOCK_X_MAX_MM 500.0f
#define BLUE_BLOCK_Y_HALF_MM 135.0f

/* 己方可见子区内部判据（300x300子区 + 15mm 容差） */
#define SUBZONE_HALF_MM 165.0f

/* 帧间追踪关联门限 */
#define TRACK_GATE_MM 240.0f

static float cdeg_to_rad(int16_t yaw_cdeg)
{
    return (float)yaw_cdeg * (LOCAL_ODOM_PI / 18000.0f);
}

static uint8_t normalize_zone_type(uint8_t raw_type)
{
    if (raw_type == 4U || raw_type == 6U) return 4U;
    if (raw_type == 5U || raw_type == 7U) return 5U;
    return 0U;
}

static float block_weight(uint8_t type)
{
    switch (type) {
    case 2U: return 15.0f; /* 伤员 15 分 */
    case 1U: return 10.0f; /* 核心物资 10 分 */
    case 0U: return 5.0f;  /* 普通物资 5 分 */
    default: return 0.0f;
    }
}

/* 判断当前帧中某物块是否已经落在同帧可见的己方安置区(4/5)内（纯相对坐标，不用世界坐标）。 */
static uint8_t inside_visible_own_zone(const CommVisionFrame *frame, float bx, float by)
{
    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *z = &frame->targets[i];
        if (normalize_zone_type(z->type) == 0U) continue;
        float yaw = cdeg_to_rad(z->yaw_cdeg);
        float nx = cosf(yaw), ny = sinf(yaw);
        float lx = -ny, ly = nx;
        float dx = bx - (float)z->x_mm;
        float dy = by - (float)z->y_mm;
        float dn = dx * nx + dy * ny;
        float dl = dx * lx + dy * ly;
        if (fabsf(dn) <= SUBZONE_HALF_MM && fabsf(dl) <= SUBZONE_HALF_MM) {
            return 1U;
        }
    }
    return 0U;
}

const CommVisionFrame *VisionView_FreshFrame(uint32_t now_ms)
{
    const CommVisionFrame *frame = comm_frame();
    if (!frame || frame->generation == 0U || frame->count > COMM_MAX_TARGETS) {
        return NULL;
    }
    if ((uint32_t)(now_ms - frame->rx_ms) >= VISION_VIEW_MAX_AGE_MS) {
        return NULL;
    }
    return frame;
}

void VisionView_UpdateHomeMemory(const CommVisionFrame *frame, uint32_t now_ms)
{
    if (!frame) return;
    float sum_x = 0.0f, sum_y = 0.0f;
    uint8_t n = 0U;
    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (normalize_zone_type(t->type) == 0U) continue;
        float x = (float)t->x_mm, y = (float)t->y_mm;
        if (hypotf(x, y) < 80.0f) continue;
        sum_x += x;
        sum_y += y;
        n++;
    }
    if (n > 0U) {
        LocalOdom_RememberHome(atan2f(sum_y / (float)n, sum_x / (float)n), now_ms);
    }
}

uint8_t VisionView_SelectBlockEx(const CommVisionFrame *frame, uint8_t unlocked,
                                 uint8_t has_ban, float ban_rel_rad,
                                 VisionBlock *out)
{
    if (!frame || !out) return 0U;
    float best_score = -1.0f;
    uint8_t found = 0U;
    const float ban_half_rad = 35.0f * (LOCAL_ODOM_PI / 180.0f);

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (t->type > 2U) continue;
        if (!unlocked && t->type != 0U) continue;

        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        float range = hypotf(x, y);
        if (range < 1.0f) continue;
        if (inside_visible_own_zone(frame, x, y)) continue;

        float bearing = atan2f(y, x);
        if (has_ban && fabsf(LocalOdom_WrapAngle(bearing - ban_rel_rad)) < ban_half_rad) {
            continue;
        }

        float score = block_weight(t->type) / (range + 0.5f * fabsf(y) + 250.0f);
        /* 孤立度加权（不做硬过滤）：
         * - 105mm 内无任何其他块(孤立单块) -> x2.5 优先吃光外围好抓块
         * - 100mm 内有冲突块(蓝块/未解锁黑橙/伤员旁异块) -> x0.12 垫底
         * - 100mm 内挤着 >=2 个同类块(厚群内部) -> x0.45 优先选群外缘 */
        uint8_t any_neighbors = 0U;
        uint8_t conflict_near = 0U;
        for (uint8_t j = 0U; j < frame->count; ++j) {
            if (j == i) continue;
            const CommVisionTarget *o = &frame->targets[j];
            if (o->type > 3U) continue;
            float d = hypotf((float)o->x_mm - x, (float)o->y_mm - y);
            if (d < 105.0f) any_neighbors++;
            uint8_t conflict = (uint8_t)(o->type == 3U ||
                                         (!unlocked && (o->type == 1U || o->type == 2U)) ||
                                         (t->type == 2U && o->type <= 2U) ||
                                         (t->type <= 1U && o->type == 2U));
            if (conflict && d < 105.0f) {
                conflict_near = 1U;
            }
        }
        if (conflict_near) {
            score *= 0.12f;
        } else if (any_neighbors == 0U) {
            score *= 2.5f;
        } else if (any_neighbors >= 2U) {
            score *= 0.45f;
        }

        if (score > best_score) {
            best_score = score;
            found = 1U;
            out->type = t->type;
            out->x_mm = x;
            out->y_mm = y;
            out->range_mm = range;
            out->bearing_rad = bearing;
            out->score = score;
        }
    }
    return found;
}

uint8_t VisionView_SelectBlock(const CommVisionFrame *frame, uint8_t unlocked,
                               VisionBlock *out)
{
    return VisionView_SelectBlockEx(frame, unlocked, 0U, 0.0f, out);
}

uint8_t VisionView_TrackBlock(const CommVisionFrame *frame, uint8_t target_type,
                              float ref_x_mm, float ref_y_mm, VisionBlock *out)
{
    if (!frame || !out || target_type > 2U) return 0U;
    float best_dist = TRACK_GATE_MM;
    uint8_t found = 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (t->type != target_type) continue;
        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        float range = hypotf(x, y);
        if (range < 1.0f) continue;
        if (inside_visible_own_zone(frame, x, y)) continue;

        float d = hypotf(x - ref_x_mm, y - ref_y_mm);
        if (d < best_dist) {
            best_dist = d;
            found = 1U;
            out->type = t->type;
            out->x_mm = x;
            out->y_mm = y;
            out->range_mm = range;
            out->bearing_rad = atan2f(y, x);
            out->score = block_weight(t->type);
        }
    }
    return found;
}

static uint8_t point_in_claw_hex(float x_mm, float y_mm)
{
    float dx = fabsf(x_mm - CLAW_HEX_CENTER_X_MM);
    float dy = fabsf(y_mm);
    float apothem = CLAW_HEX_CHECK_SIDE_MM * (0.5f * SQRT3_F);
    return (uint8_t)(dy <= apothem &&
                     (dy + SQRT3_F * dx) <= (SQRT3_F * CLAW_HEX_CHECK_SIDE_MM));
}

PocketCheckResult VisionView_CheckClawPocket(const CommVisionFrame *frame,
                                             uint8_t target_type,
                                             uint8_t unlocked,
                                             uint8_t *out_count)
{
    uint8_t cnt[4] = {0U, 0U, 0U, 0U};
    if (out_count) *out_count = 0U;
    if (!frame) return POCKET_OK;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (t->type > 3U) continue;
        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        if (point_in_claw_hex(x, y)) {
            cnt[t->type]++;
        }
    }

    if (cnt[3] > 0U) return POCKET_REJECT_DANGER;
    if (!unlocked && (cnt[1] > 0U || cnt[2] > 0U)) return POCKET_REJECT_RULE;

    uint8_t supplies = (uint8_t)(cnt[0] + cnt[1]);
    if (target_type == 2U) {
        if (supplies > 0U || cnt[2] > 1U) return POCKET_REJECT_RULE;
        if (out_count) *out_count = (cnt[2] > 0U) ? 1U : 1U;
    } else {
        if (cnt[2] > 0U || supplies > 3U) return POCKET_REJECT_RULE;
        if (out_count) *out_count = (supplies > 0U) ? supplies : 1U;
    }
    return POCKET_OK;
}

PocketCheckResult VisionView_CheckApproachHazard(const CommVisionFrame *frame,
                                                 uint8_t target_type,
                                                 float target_x_mm,
                                                 float target_y_mm,
                                                 uint8_t unlocked)
{
    if (!frame) return POCKET_OK;
    uint8_t supplies_near = (target_type <= 1U) ? 1U : 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (t->type > 3U) continue;
        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        float dx = x - target_x_mm;
        float dy = y - target_y_mm;

        /* 排除被追踪目标本身 */
        if (t->type == target_type && hypotf(dx, dy) < 28.0f) continue;

        /* 检查目标未来的正六边形包络(边长88mm) + 车头到目标之间的前向套入走廊 */
        float adx = fabsf(dx);
        float ady = fabsf(dy);
        uint8_t in_future_hex = (uint8_t)(ady <= 88.0f * (0.5f * SQRT3_F) &&
                                          (ady + SQRT3_F * adx) <= (SQRT3_F * 88.0f));
        uint8_t in_front_corridor = (uint8_t)(dx >= -95.0f && dx <= 15.0f && ady <= 92.0f);

        if (t->type == 3U && (in_future_hex || in_front_corridor)) {
            return POCKET_REJECT_DANGER;
        }
        if (!unlocked && (t->type == 1U || t->type == 2U) &&
            (in_future_hex || (dx >= -85.0f && dx <= 10.0f && ady <= 75.0f))) {
            return POCKET_REJECT_RULE;
        }
        if (target_type == 2U && t->type <= 2U && in_future_hex) {
            return POCKET_REJECT_RULE;
        }
        if (target_type <= 1U && t->type == 2U && in_future_hex) {
            return POCKET_REJECT_RULE;
        }
        if (target_type <= 1U && t->type <= 1U && in_future_hex) {
            supplies_near++;
            if (supplies_near > 3U) return POCKET_REJECT_RULE;
        }
    }
    return POCKET_OK;
}

uint8_t VisionView_BlueInClaw(const CommVisionFrame *frame)
{
    if (!frame) return 0U;
    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (t->type != 3U) continue;
        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        if (point_in_claw_hex(x, y) ||
            (x >= 60.0f && x <= 225.0f && fabsf(y) <= 92.0f)) {
            return 1U;
        }
    }
    return 0U;
}

int8_t VisionView_FrontObstacleAvoid(const CommVisionFrame *frame,
                                     uint8_t unlocked, uint8_t is_casualty)
{
    if (!frame) return 0;
    float nearest_x = 1.0e9f;
    float nearest_y = 0.0f;
    uint8_t hit = 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        uint8_t avoid = 0U;
        if (t->type == 3U) {
            avoid = 1U; /* 蓝块始终严禁顶进安全区 */
        } else if (!unlocked && (t->type == 1U || t->type == 2U)) {
            avoid = 1U; /* 未解锁前绝不顺手把黑/橙顶进安全区 */
        } else if (is_casualty && (t->type == 0U || t->type == 1U)) {
            avoid = 1U; /* 送伤员时不把物资顶进伤员区扣分 */
        }
        if (!avoid) continue;

        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        if (x >= BLUE_BLOCK_X_MIN_MM && x <= BLUE_BLOCK_X_MAX_MM &&
            fabsf(y) <= BLUE_BLOCK_Y_HALF_MM && x < nearest_x) {
            nearest_x = x;
            nearest_y = y;
            hit = 1U;
        }
    }
    if (!hit) return 0;
    return (nearest_y <= 0.0f) ? +1 : -1;
}

int8_t VisionView_BlueBlockingFront(const CommVisionFrame *frame)
{
    return VisionView_FrontObstacleAvoid(frame, 1U, 0U);
}

uint8_t VisionView_FindZone(const CommVisionFrame *frame, uint8_t want_zone_type,
                            float pre_offset_mm, VisionZone *out)
{
    if (!frame || !out) return 0U;
    uint8_t want = normalize_zone_type(want_zone_type);
    if (want == 0U) return 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];
        if (normalize_zone_type(t->type) != want) continue;
        float x = (float)t->x_mm;
        float y = (float)t->y_mm;
        float yaw = cdeg_to_rad(t->yaw_cdeg);
        out->type = want;
        out->x_mm = x;
        out->y_mm = y;
        out->yaw_rad = yaw;
        out->range_mm = hypotf(x, y);
        out->bearing_rad = atan2f(y, x);
        /* 入口法线指向区内，反方向退 pre_offset_mm 即入口正前预对准点 */
        out->pre_x_mm = x - pre_offset_mm * cosf(yaw);
        out->pre_y_mm = y - pre_offset_mm * sinf(yaw);
        return 1U;
    }
    return 0U;
}

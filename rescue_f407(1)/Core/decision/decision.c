#include "decision.h"
#include "field_config.h"
#include "comm_nano.h"
#include "motion.h"
#include "startup.h"
#include "enclosure.h"
#include <math.h>
#include <string.h>

/* 搜索与投放参数集中在这里，现场调整只改这几行。 */
#define DECISION_STARTUP_TIMEOUT_MS 30000U
#define DECISION_SCAN_RATE_RAD_S 1.5f
#define DECISION_SCAN_SETTLE_MS 100U
#define DECISION_VISION_MAX_AGE_MS 500U
#define DECISION_CAPTURE_SPEED_MM_S 120.0f
#define DECISION_CAPTURE_CENTER_MM 100.0f
#define DECISION_CAPTURE_RANGE_TOL_MM 10.0f
#define DECISION_CAPTURE_ANGLE_TOL_RAD 0.06f
#define DECISION_CAPTURE_MAX_STEP_MM 250.0f
#define DECISION_CAPTURE_FRAME_TIMEOUT_MS 1000U
#define DECISION_ALIGN_RATE_RAD_S 1.0f
#define DECISION_SETTLE_MS 150U
#define DECISION_ENCLOSURE_TIMEOUT_MS 5000U
#define DECISION_DELIVER_SPEED_MM_S 150.0f
#define DECISION_DELIVER_BACK_MM 300.0f
#define DECISION_DELIVER_BACK_SPEED_MM_S 100.0f
#define DECISION_DELIVER_TURN_RATE_RAD_S 1.2f
#define DECISION_DELIVER_BACKOFF_MM 200.0f
#define DECISION_DELIVER_RETRY_LIMIT 3U
#define DECISION_DELIVER_MAX_BACKOFFS 2U
#define DECISION_DELIVER_VIA_OFFSET_MM 350.0f
#define DECISION_RECOVER_MS 300U
#define DECISION_FIELD_MARGIN_MM 100.0f

/* 推散参数 */
#define DECISION_SPREAD_PAIR_MM 100.0f
#define DECISION_SPREAD_SWEEP_FWD_MM 700.0f
#define DECISION_SPREAD_SWEEP_FWD_SPEED_MM_S 800.0f
#define DECISION_SPREAD_SWEEP_BACK_MM 600.0f
#define DECISION_SPREAD_SWEEP_BACK_SPEED_MM_S 600.0f
#define DECISION_SPREAD_SWEEP_TURN_RATE_RAD_S 3.0f
#define DECISION_SPREAD_SWEEP_TURN_GAIN 3.0f
#define DECISION_SPREAD_SWEEP_TURN_MIN_MS 3500U
#define DECISION_SPREAD_SWEEP_LEFT_DEG 100.0f
#define DECISION_SPREAD_SWEEP_RIGHT_DEG 60.0f
#define DECISION_SPREAD_VISION_TIMEOUT_MS 3000U
#define DECISION_SPREAD_FRAME_WAIT_MS 600U
#define DECISION_SPREAD_MAX_ATTEMPTS 20U

/* 左转正号：若实车 Motion_Turn 正角度是顺时针，请改为 -1.0f */
#define DECISION_SPREAD_SWEEP_TURN_SIGN (+1.0f)

typedef struct {
    DecisionStateId state;
    uint32_t init_ms;
    uint32_t state_ms;
    uint8_t entered;
    uint8_t active;
    uint8_t target_type;
    uint8_t holding_cargo;
    uint8_t cmd_started;
    uint8_t enclosure_down;
    uint8_t sweep_aborted;
    uint8_t deliver_has_via;
    uint8_t deliver_backoffs;
    Pose target_field;
    Pose capture_stop;
    Pose drop_pose;
    Pose deliver_via;
    float capture_heading;
    float capture_step_mm;

    /* 推散用 */
    uint8_t spread_attempts;
    uint8_t sweep_step;
} Decision;

static Decision s;
DecisionStatus g_decision_status;

static float normalize_angle(float angle)
{
    return remainderf(angle, 2.0f * FIELD_PI);
}

static uint8_t point_in_rect(Pose p, const FieldRect *r)
{
    if (!r) return 0;
    return (p.x_mm >= r->x_min) && (p.x_mm <= r->x_max) &&
           (p.y_mm >= r->y_min) && (p.y_mm <= r->y_max);
}

static void enter_state(DecisionStateId state, uint32_t now_ms)
{
    s.state = state;
    s.state_ms = now_ms;
    s.entered = 1U;
    g_decision_status.state = (uint32_t)state;
}

static void update_status(uint32_t now_ms)
{
    g_decision_status.state = (uint32_t)s.state;
    g_decision_status.active = s.active;
    g_decision_status.now_ms = now_ms;
    g_decision_status.holding_cargo = s.holding_cargo;
    g_decision_status.target_type = s.target_type;
    g_decision_status.last_result = (uint32_t)Motion_GetResult();
    g_decision_status.target_field = s.target_field;
    g_decision_status.capture_stop = s.capture_stop;
    g_decision_status.drop_pose = s.drop_pose;
    g_decision_status.capture_heading = s.capture_heading;
    g_decision_status.unlocked = g_decision_status.normal_delivered > 0U;
}

static void begin_search(uint32_t now_ms)
{
    s.target_type = 0xFFU;
    s.sweep_aborted = 0U;
    s.deliver_has_via = 0U;
    enter_state(DECISION_SEARCH_SCAN, now_ms);
}

static void begin_recover(uint32_t now_ms)
{
    s.sweep_aborted = 0U;
    enter_state(DECISION_RECOVER, now_ms);
}

static void begin_deliver_retry(uint32_t now_ms)
{
    enter_state(DECISION_DELIVER_RETRY, now_ms);
}

/* 只用通信层已校验的新鲜帧及该帧的位姿参考。 */
static const CommVisionFrame *vision_for_decision(uint32_t now_ms,
                                                   Pose *reference)
{
    const CommVisionFrame *frame = comm_frame();

    if (!frame ||
        frame->count > COMM_MAX_TARGETS ||
        now_ms - frame->rx_ms >= DECISION_VISION_MAX_AGE_MS ||
        !Pose_VisionReference(frame, reference)) {
        return NULL;
    }

    return frame;
}

static Pose target_in_route(Pose reference,
                            const CommVisionTarget *target)
{
    const float c = cosf(reference.theta_rad);
    const float sn = sinf(reference.theta_rad);

    return (Pose){
        reference.x_mm + c * target->x_mm - sn * target->y_mm,
        reference.y_mm + sn * target->x_mm + c * target->y_mm,
        reference.theta_rad
    };
}

static uint8_t field_point_ok(Pose p)
{
    return (fabsf(p.x_mm) <=
            (FIELD_HALF_MM - DECISION_FIELD_MARGIN_MM)) &&
           (fabsf(p.y_mm) <=
            (FIELD_HALF_MM - DECISION_FIELD_MARGIN_MM));
}

/* 求线段落在单轴区间内的参数范围；两个轴的范围相交即碰到矩形。 */
static uint8_t clip_zone_axis(float origin, float delta,
                              float low, float high,
                              float *enter, float *leave)
{
    if (delta == 0.0f) {
        return origin >= low && origin <= high;
    }

    float a = (low - origin) / delta;
    float b = (high - origin) / delta;

    *enter = fmaxf(*enter, fminf(a, b));
    *leave = fminf(*leave, fmaxf(a, b));

    return *enter <= *leave;
}

static uint8_t segment_hits_rect(Pose start, Pose end,
                                 const FieldRect *rect,
                                 float pad_mm)
{
    if (!rect) return 0U;

    float enter = 0.0f;
    float leave = 1.0f;

    return (uint8_t)(
        clip_zone_axis(start.x_mm,
                       end.x_mm - start.x_mm,
                       rect->x_min - pad_mm,
                       rect->x_max + pad_mm,
                       &enter, &leave) &&
        clip_zone_axis(start.y_mm,
                       end.y_mm - start.y_mm,
                       rect->y_min - pad_mm,
                       rect->y_max + pad_mm,
                       &enter, &leave)
    );
}
/* 直接使用 K230 车体系相对坐标选最近合法块，不对物块位置做场地边界/区域校验。 */
static uint8_t select_candidate(const CommVisionFrame *frame,
                                Pose reference)
{
    const Pose p = Pose_Get();
    const uint8_t wanted_type = s.target_type;
    float best_range = INFINITY;
    uint8_t found = 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *t = &frame->targets[i];

        if (t->type > 2U) continue;
        if (!g_decision_status.normal_delivered && t->type != 0U) continue;
        if (wanted_type <= 2U && t->type != wanted_type) continue;

        const float range = hypotf(t->x_mm, t->y_mm);
        if (range < 1.0f || range >= best_range) continue;

        const float heading = atan2f(t->y_mm, t->x_mm);
        const float distance = range - DECISION_CAPTURE_CENTER_MM;
        const float direction = normalize_angle(p.theta_rad + heading);

        const Pose stop = {
            p.x_mm + cosf(direction) * distance,
            p.y_mm + sinf(direction) * distance,
            direction
        };

        best_range = range;
        found = 1U;
        s.target_type = t->type;
        s.target_field = target_in_route(reference, t);
        s.capture_stop = stop;
        s.capture_heading = heading;
        s.capture_step_mm = fminf(distance,
                                  DECISION_CAPTURE_MAX_STEP_MM);
    }

    return found;
}

static Pose spread_endpoint(Pose start, float distance)
{
    start.x_mm += distance * cosf(start.theta_rad);
    start.y_mm += distance * sinf(start.theta_rad);
    return start;
}

static uint8_t spread_segment_ok(Pose start, Pose end,
                                 const FieldRect *own)
{
    /* 场地内缩后的矩形是凸集；己方安置区则要检查整条线段，包括擦边。 */
    if (!field_point_ok(start) ||
        !field_point_ok(end) ||
        !own) {
        return 0U;
    }

    return (uint8_t)!segment_hits_rect(start, end, own, 0.0f);
}

#define SPREAD_LEFT_RAD \
    (DECISION_SPREAD_SWEEP_TURN_SIGN * \
     DECISION_SPREAD_SWEEP_LEFT_DEG * (FIELD_PI / 180.0f))

#define SPREAD_RIGHT_RAD \
    (DECISION_SPREAD_SWEEP_TURN_SIGN * \
     DECISION_SPREAD_SWEEP_RIGHT_DEG * (FIELD_PI / 180.0f))

/* 检查实际执行的单段前进+原地左右扫动+后退路径，确保不越界且不侵入己方安置区。 */
static uint8_t spread_path_ok(Pose start, float heading,
                              const FieldRect *own)
{
    start.theta_rad = heading;

    Pose tip = spread_endpoint(start,
                               DECISION_SPREAD_SWEEP_FWD_MM);
    Pose back = spread_endpoint(tip,
                                -DECISION_SPREAD_SWEEP_BACK_MM);

    if (!spread_segment_ok(start, tip, own) ||
        !spread_segment_ok(tip, back, own)) {
        return 0U;
    }

    /* 原地左右扫动时，车头前伸不能扫入己方安置区。 */
    if (segment_hits_rect(tip, tip, own,
                          FIELD_FRONT_OVERHANG_MM)) {
        return 0U;
    }

    return 1U;
}

/* 若当前位置到投放点的直线会穿越己方安置区，先绕到安置区正前方的安全过渡点。 */
static void plan_deliver_route(void)
{
    const Pose p = Pose_Get();
    const FieldRect *own = Field_GetSafeZone(0U);

    if (own && segment_hits_rect(p, s.drop_pose, own, 0.0f)) {
        const float sign =
            (s.drop_pose.y_mm >= 0.0f) ? 1.0f : -1.0f;

        const float max_xy =
            FIELD_HALF_MM - DECISION_FIELD_MARGIN_MM;

        const float via_x =
            fmaxf(-max_xy, fminf(p.x_mm, max_xy));

        const float via_y =
            sign * (FIELD_ZONE_INNER_EDGE_MM -
                    DECISION_DELIVER_VIA_OFFSET_MM);

        s.deliver_via = (Pose){via_x, via_y, 0.0f};
        s.deliver_has_via = 1U;
    } else {
        s.deliver_has_via = 0U;
    }
}

/* 选择一组成簇物块，并检查整套推散路线。
 * 返回1表示找到需要推散的目标；返回0表示不需要推散或视觉不可用。 */
static uint8_t select_spread_candidate(const CommVisionFrame *frame,
                                       Pose reference)
{
    const Pose p = Pose_Get();
    const FieldRect *own = Field_GetSafeZone(0U);

    float best = 1.0e30f;
    uint8_t found = 0U;

    for (uint8_t i = 0U; i < frame->count; ++i) {
        const CommVisionTarget *ti = &frame->targets[i];

        /* 只推普通、核心和伤员，跳过危险块和己方安置区内的物块。 */
        if (ti->type > 2U) continue;

        const Pose first = target_in_route(reference, ti);
        if (point_in_rect(first, own)) continue;

        for (uint8_t j = (uint8_t)(i + 1U);
             j < frame->count; ++j) {
            const CommVisionTarget *tj = &frame->targets[j];

            float dx, dy, d2, da, db;

            if (tj->type > 2U) continue;

            const Pose second = target_in_route(reference, tj);
            if (point_in_rect(second, own)) continue;

            dx = first.x_mm - second.x_mm;
            dy = first.y_mm - second.y_mm;
            d2 = dx * dx + dy * dy;

            /* 两两距离都大于阈值，说明这组不挤。 */
            if (d2 > DECISION_SPREAD_PAIR_MM *
                     DECISION_SPREAD_PAIR_MM) {
                continue;
            }

            /* 选这对里离车更近的块作为推散目标。 */
            da = hypotf(first.x_mm - p.x_mm,
                        first.y_mm - p.y_mm);

            db = hypotf(second.x_mm - p.x_mm,
                        second.y_mm - p.y_mm);

            const Pose target = (da <= db) ? first : second;

            /* 推散方向：从当前车位指向目标块。 */
            dx = target.x_mm - p.x_mm;
            dy = target.y_mm - p.y_mm;

            if (d2 >= best || hypotf(dx, dy) < 1.0f) {
                continue;
            }

            if (!spread_path_ok(p, atan2f(dy, dx), own)) {
                continue;
            }

            best = d2;
            found = 1U;
            s.target_type = (da <= db) ? ti->type : tj->type;
            s.target_field = target;
        }
    }

    return found;
}

typedef enum {
    SWEEP_STEP_LOWER,       /* 双舵机降落 */
    SWEEP_STEP_ALIGN,       /* 对准推散目标 */
    SWEEP_STEP_FWD,         /* 正前方前进 600mm */
    SWEEP_STEP_TURN_RIGHT,  /* 相对起始方向右转 60° */
    SWEEP_STEP_TURN_LEFT,   /* 从 -60° 向左转 100° 到 40° */
    SWEEP_STEP_TURN_RESTORE,/* 从 40° 向右转 40° 回正 */
    SWEEP_STEP_RAISE,       /* 双舵机升起 */
    SWEEP_STEP_BACK,        /* 回退 400mm */
    SWEEP_STEP_COUNT
} SweepStep;

/* 推散中途若围挡处于放下状态，任何异常退出前必须先升起围挡。 */
static void sweep_abort(uint8_t to_recover, uint32_t now_ms)
{
    Motion_Stop();

    if (s.enclosure_down ||
        (s.sweep_step > (uint8_t)SWEEP_STEP_LOWER &&
         s.sweep_step < (uint8_t)SWEEP_STEP_RAISE)) {

        s.sweep_aborted = to_recover ? 2U : 1U;
        s.sweep_step = (uint8_t)SWEEP_STEP_RAISE;
        s.cmd_started = 0U;
        s.state_ms = now_ms;
        return;
    }

    if (to_recover) {
        begin_recover(now_ms);
    } else {
        begin_search(now_ms);
    }
}

/* 每段下发前用当前位姿再查一次，受阻后的后退也不能越界。 */
static void spread_distance(float distance, float speed,
                            uint32_t now_ms)
{
    Pose start = Pose_Get();

    if (!spread_segment_ok(start,
                           spread_endpoint(start, distance),
                           Field_GetSafeZone(0U))) {
        sweep_abort(0U, now_ms);
        return;
    }

    Motion_Distance(distance, speed, now_ms);
}
static void spread_sweep_start_motion_step(uint32_t now_ms)
{
    switch ((SweepStep)s.sweep_step) {
    case SWEEP_STEP_ALIGN:
    {
        Pose p = Pose_Get();

        float heading = atan2f(s.target_field.y_mm - p.y_mm,
                               s.target_field.x_mm - p.x_mm);

        Motion_Turn(normalize_angle(heading - p.theta_rad),
                    DECISION_ALIGN_RATE_RAD_S, now_ms);
        break;
    }

    case SWEEP_STEP_FWD:
        spread_distance(DECISION_SPREAD_SWEEP_FWD_MM,
                        DECISION_SPREAD_SWEEP_FWD_SPEED_MM_S,
                        now_ms);
        break;

    case SWEEP_STEP_TURN_RIGHT:
        Motion_TurnTuned(-SPREAD_RIGHT_RAD,
                         DECISION_SPREAD_SWEEP_TURN_RATE_RAD_S,
                         DECISION_SPREAD_SWEEP_TURN_GAIN,
                         DECISION_SPREAD_SWEEP_TURN_MIN_MS,
                         now_ms);
        break;

    case SWEEP_STEP_TURN_LEFT:
        Motion_TurnTuned(SPREAD_LEFT_RAD,
                         DECISION_SPREAD_SWEEP_TURN_RATE_RAD_S,
                         DECISION_SPREAD_SWEEP_TURN_GAIN,
                         DECISION_SPREAD_SWEEP_TURN_MIN_MS,
                         now_ms);
        break;

    case SWEEP_STEP_TURN_RESTORE:
        /* 左转100°后相对起始方向净左偏40°，右转40°回正。 */
        Motion_TurnTuned(SPREAD_RIGHT_RAD - SPREAD_LEFT_RAD,
                         DECISION_SPREAD_SWEEP_TURN_RATE_RAD_S,
                         DECISION_SPREAD_SWEEP_TURN_GAIN,
                         DECISION_SPREAD_SWEEP_TURN_MIN_MS,
                         now_ms);
        break;

    case SWEEP_STEP_BACK:
        spread_distance(-DECISION_SPREAD_SWEEP_BACK_MM,
                        DECISION_SPREAD_SWEEP_BACK_SPEED_MM_S,
                        now_ms);
        break;

    default:
        break;
    }
}

static void begin_opening_spread(uint32_t now_ms)
{
    const Pose p = Pose_Get();
    const Pose target = {0.0f, 0.0f, 0.0f};

    /* 场地中心 */
    const float dx = target.x_mm - p.x_mm;
    const float dy = target.y_mm - p.y_mm;
    const float heading = atan2f(dy, dx);

    if (hypotf(dx, dy) < 1.0f ||
        !spread_path_ok(p, heading, Field_GetSafeZone(0U))) {
        begin_search(now_ms);
        return;
    }

    s.target_field = target;
    s.target_type = 0xFFU;
    enter_state(DECISION_SPREAD_SWEEP, now_ms);
}

static FieldZoneId zone_for_target(uint8_t type)
{
    return (type == 2U) ?
           FIELD_ZONE_OWN_CASUALTY :
           FIELD_ZONE_OWN_MATERIAL;
}

void Decision_Init(uint32_t now_ms)
{
    memset(&s, 0, sizeof s);
    memset(&g_decision_status, 0, sizeof g_decision_status);

    s.state = DECISION_WAIT_STARTUP;
    s.init_ms = now_ms;
    s.state_ms = now_ms;
    s.target_type = 0xFFU;

    /* 保留一个合法投放点，Field 配置异常时也不会把车指向 (0,0)。 */
    (void)Field_GetDropPose(FIELD_ZONE_OWN_MATERIAL,
                            &s.drop_pose);

    g_decision_status.magic = DECISION_STATUS_MAGIC;
    g_decision_status.state = (uint32_t)DECISION_WAIT_STARTUP;
    g_decision_status.now_ms = now_ms;
    g_decision_status.target_type = 0xFFU;
    g_decision_status.last_result = (uint32_t)MOTION_IDLE;
}

uint8_t Decision_Active(void)
{
    return s.active;
}

const DecisionStatus *Decision_GetStatus(void)
{
    return &g_decision_status;
}

void Decision_Step(uint32_t now_ms)
{
    MotionResult result;

    if (!s.active) {
        uint8_t startup_done = Startup_Done();
        uint8_t startup_blocked = Startup_Blocked();

        if (startup_done || startup_blocked ||
            (uint32_t)(now_ms - s.init_ms) >=
            DECISION_STARTUP_TIMEOUT_MS) {

            Motion_Stop();
            s.active = 1U;

            if (startup_done) {
                begin_opening_spread(now_ms);
            } else {
                /* 开局进场受阻或超时后立即跳过推散，从当前位置开始搜索。 */
                begin_search(now_ms);
            }
        }

        update_status(now_ms);
        return;
    }

    result = Motion_GetResult();

    switch (s.state) {
    case DECISION_WAIT_STARTUP:
        /* 接管后不会再停留在这里；保留分支防止状态被误置。 */
        begin_search(now_ms);
        break;

    case DECISION_SEARCH_SCAN:
        if (s.entered) {
            s.entered = 0U;
            Motion_Turn(2.0f * FIELD_PI,
                        DECISION_SCAN_RATE_RAD_S,
                        now_ms);
            break;
        }

        /* 扫描途中命中即围取；没有目标时原地开始下一圈。 */
        if ((uint32_t)(now_ms - s.state_ms) >=
            DECISION_SCAN_SETTLE_MS) {

            Pose reference;
            const CommVisionFrame *frame =
                vision_for_decision(now_ms, &reference);

            if (frame && select_candidate(frame, reference)) {
                Motion_Stop();
                enter_state(DECISION_CAPTURE_SETTLE, now_ms);
                break;
            }
        }

        if (result == MOTION_DONE) {
            begin_search(now_ms);
        } else if (result == MOTION_BLOCKED) {
            begin_recover(now_ms);
        }
        break;

    case DECISION_CAPTURE_GO:
    case DECISION_CAPTURE_ALIGN:
    {
        Pose reference;

        if (result == MOTION_BLOCKED ||
            !vision_for_decision(now_ms, &reference)) {
            Motion_Stop();
            begin_recover(now_ms);
        } else if (s.entered) {
            s.entered = 0U;

            if (s.state == DECISION_CAPTURE_ALIGN) {
                Motion_Turn(s.capture_heading,
                            DECISION_ALIGN_RATE_RAD_S,
                            now_ms);
            } else {
                Motion_Distance(s.capture_step_mm,
                                DECISION_CAPTURE_SPEED_MM_S,
                                now_ms);
            }
        } else if (result == MOTION_DONE) {
            enter_state(DECISION_CAPTURE_SETTLE, now_ms);
        }
        break;
    }

    case DECISION_CAPTURE_SETTLE:
    {
        const uint32_t elapsed_ms = now_ms - s.state_ms;

        if (elapsed_ms < DECISION_SETTLE_MS) {
            break;
        }

        Pose reference;
        const CommVisionFrame *frame =
            vision_for_decision(now_ms, &reference);

        /* 转向或平移后，必须使用停车稳定后收到的车体相对坐标。 */
        if (!frame ||
            (int32_t)(frame->rx_ms - s.state_ms) <
            (int32_t)DECISION_SETTLE_MS) {

            if (elapsed_ms >= DECISION_CAPTURE_FRAME_TIMEOUT_MS) {
                begin_recover(now_ms);
            }
            break;
        }

        if (!select_candidate(frame, reference)) {
            begin_recover(now_ms);
        } else if (fabsf(s.capture_heading) >
                   DECISION_CAPTURE_ANGLE_TOL_RAD) {
            enter_state(DECISION_CAPTURE_ALIGN, now_ms);
        } else if (fabsf(s.capture_step_mm) >
                   DECISION_CAPTURE_RANGE_TOL_MM) {
            enter_state(DECISION_CAPTURE_GO, now_ms);
        } else {
            enter_state(DECISION_CAPTURE_LOWER, now_ms);
        }
        break;
    }
    /* 夹取阶段视觉失效：停车后检查是否存在成簇物块。 */
static void begin_capture_spread(uint32_t now_ms)
{
    Motion_Stop();

    /* 已经持有物块或围挡处于放下状态时，不允许启动推散。 */
    if (s.holding_cargo || s.enclosure_down) {
        begin_recover(now_ms);
        return;
    }

    s.target_type = 0xFFU;
    enter_state(DECISION_SPREAD_CHECK, now_ms);
}



    case DECISION_SEARCH_SCAN:
        if (s.entered) {
            s.entered = 0U;
            Motion_Turn(2.0f * FIELD_PI,
                        DECISION_SCAN_RATE_RAD_S,
                        now_ms);
            break;
        }

        if ((uint32_t)(now_ms - s.state_ms) >=
            DECISION_SCAN_SETTLE_MS) {

            Pose reference;
            const CommVisionFrame *frame =
                vision_for_decision(now_ms, &reference);

            if (frame && select_candidate(frame, reference)) {
                Motion_Stop();
                enter_state(DECISION_CAPTURE_SETTLE, now_ms);
                break;
            }
        }

        if (result == MOTION_DONE) {
            begin_search(now_ms);
        } else if (result == MOTION_BLOCKED) {
            begin_recover(now_ms);
        }
        break;

    case DECISION_CAPTURE_GO:
    case DECISION_CAPTURE_ALIGN:
    {
        Pose reference;

        /* 底盘受阻仍走原来的恢复流程。 */
        if (result == MOTION_BLOCKED) {
            Motion_Stop();
            begin_recover(now_ms);
        }
        /* 视觉失效则停车，进入一次推散检查。 */
        else if (!vision_for_decision(now_ms, &reference)) {
            begin_capture_spread(now_ms);
        }
        else if (s.entered) {
            s.entered = 0U;

            if (s.state == DECISION_CAPTURE_ALIGN) {
                Motion_Turn(s.capture_heading,
                            DECISION_ALIGN_RATE_RAD_S,
                            now_ms);
            } else {
                Motion_Distance(s.capture_step_mm,
                                DECISION_CAPTURE_SPEED_MM_S,
                                now_ms);
            }
        }
        else if (result == MOTION_DONE) {
            enter_state(DECISION_CAPTURE_SETTLE, now_ms);
        }
        break;
    }

    case DECISION_CAPTURE_SETTLE:
    {
        const uint32_t elapsed_ms = now_ms - s.state_ms;

        if (elapsed_ms < DECISION_SETTLE_MS) {
            break;
        }

        Pose reference;
        const CommVisionFrame *frame =
            vision_for_decision(now_ms, &reference);

        /* 转向或平移后，必须使用停车稳定后收到的车体相对坐标。 */
        if (!frame ||
            (int32_t)(frame->rx_ms - s.state_ms) <
            (int32_t)DECISION_SETTLE_MS) {

            if (elapsed_ms >= DECISION_CAPTURE_FRAME_TIMEOUT_MS) {
                begin_capture_spread(now_ms);
            }
            break;
        }

        if (!select_candidate(frame, reference)) {
            begin_capture_spread(now_ms);
        }
        else if (fabsf(s.capture_heading) >
                 DECISION_CAPTURE_ANGLE_TOL_RAD) {
            enter_state(DECISION_CAPTURE_ALIGN, now_ms);
        }
        else if (fabsf(s.capture_step_mm) >
                 DECISION_CAPTURE_RANGE_TOL_MM) {
            enter_state(DECISION_CAPTURE_GO, now_ms);
        }
        else {
            enter_state(DECISION_CAPTURE_LOWER, now_ms);
        }
        break;
    }

    case DECISION_CAPTURE_LOWER:
    {
        if (s.entered) {
            s.entered = 0U;
            s.cmd_started = 0U;
        }

        if (!s.cmd_started) {
            Pose reference;

            if (!vision_for_decision(now_ms, &reference)) {
                Motion_Stop();
                begin_capture_spread(now_ms);
                break;
            }

            if (Motion_Enclosure(ENCLOSURE_DOWN, now_ms)) {
                s.enclosure_down = 1U;
                s.cmd_started = 1U;
                s.state_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - s.state_ms) >=
                     DECISION_ENCLOSURE_TIMEOUT_MS) {
                begin_recover(now_ms);
            }
            break;
        }

        if (result == MOTION_DONE) {
            s.holding_cargo = 1U;
            s.deliver_backoffs = 0U;
            g_decision_status.deliver_retries = 0U;
            g_decision_status.capture_count++;

            if (!Field_GetDropPose(zone_for_target(s.target_type),
                                   &s.drop_pose)) {
                /* Field 配置异常时退回物资区停靠点，保证 drop_pose 合法。 */
                (void)Field_GetDropPose(FIELD_ZONE_OWN_MATERIAL,
                                        &s.drop_pose);
            }

            plan_deliver_route();
            enter_state(DECISION_DELIVER_GO, now_ms);
        }
        else if ((uint32_t)(now_ms - s.state_ms) >=
                 DECISION_ENCLOSURE_TIMEOUT_MS) {
            begin_recover(now_ms);
        }
        break;
    }

    case DECISION_DELIVER_GO:
        if (s.entered) {
            const Pose goal =
                s.deliver_has_via ? s.deliver_via : s.drop_pose;

            s.entered = 0U;

            Motion_Point(goal.x_mm, goal.y_mm,
                         DECISION_DELIVER_SPEED_MM_S,
                         now_ms);
            break;
        }

        if (result == MOTION_DONE) {
            if (s.deliver_has_via) {
                s.deliver_has_via = 0U;
                enter_state(DECISION_DELIVER_GO, now_ms);
            } else {
                enter_state(DECISION_DELIVER_ALIGN, now_ms);
            }
        }
        else if (result == MOTION_BLOCKED) {
            begin_deliver_retry(now_ms);
        }
        break;

    case DECISION_DELIVER_ALIGN:
        if (s.entered) {
            Pose p = Pose_Get();
            s.entered = 0U;

            Motion_Turn(normalize_angle(s.drop_pose.theta_rad -
                                        p.theta_rad),
                        DECISION_ALIGN_RATE_RAD_S,
                        now_ms);
            break;
        }

        if (result == MOTION_DONE) {
            enter_state(DECISION_DELIVER_SETTLE, now_ms);
        }
        else if (result == MOTION_BLOCKED) {
            begin_deliver_retry(now_ms);
        }
        break;

    case DECISION_DELIVER_SETTLE:
        if (s.entered) {
            s.entered = 0U;
            break;
        }

        if ((uint32_t)(now_ms - s.state_ms) >=
            DECISION_SETTLE_MS) {
            enter_state(DECISION_DELIVER_RAISE, now_ms);
        }
        break;

    case DECISION_DELIVER_RAISE:
        if (s.entered) {
            s.entered = 0U;
            s.cmd_started = 0U;
        }

        if (!s.cmd_started) {
            if (Motion_Enclosure(ENCLOSURE_UP, now_ms)) {
                s.cmd_started = 1U;
                s.state_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - s.state_ms) >=
                     DECISION_ENCLOSURE_TIMEOUT_MS) {
                begin_deliver_retry(now_ms);
            }
            break;
        }

        if (result == MOTION_DONE) {
            s.enclosure_down = 0U;
            s.holding_cargo = 0U;
            s.deliver_backoffs = 0U;
            g_decision_status.deliver_retries = 0U;
            g_decision_status.deliver_count++;

            if (s.target_type == 0U) {
                g_decision_status.normal_delivered++;
            }

            g_decision_status.unlocked =
                g_decision_status.normal_delivered > 0U;

            enter_state(DECISION_DELIVER_REVERSE, now_ms);
        }
        else if ((uint32_t)(now_ms - s.state_ms) >=
                 DECISION_ENCLOSURE_TIMEOUT_MS) {
            begin_deliver_retry(now_ms);
        }
        break;

    case DECISION_DELIVER_REVERSE:
        if (s.entered) {
            s.entered = 0U;

            Motion_Distance(-DECISION_DELIVER_BACK_MM,
                            DECISION_DELIVER_BACK_SPEED_MM_S,
                            now_ms);
            break;
        }

        if (result == MOTION_DONE) {
            enter_state(DECISION_DELIVER_TURN, now_ms);
        }
        else if (result == MOTION_BLOCKED) {
            /* 货已放下，倒车受阻不阻塞流程，直接原地转。 */
            enter_state(DECISION_DELIVER_TURN, now_ms);
        }
        break;

    case DECISION_DELIVER_TURN:
        if (s.entered) {
            s.entered = 0U;

            Motion_Turn(FIELD_PI,
                        DECISION_DELIVER_TURN_RATE_RAD_S,
                        now_ms);
            break;
        }

        if (result == MOTION_DONE) {
            begin_search(now_ms);
        }
        else if (result == MOTION_BLOCKED) {
            begin_recover(now_ms);
        }
        break;

    case DECISION_DELIVER_RETRY:
        if (s.entered) {
            s.entered = 0U;
            Motion_Stop();
            g_decision_status.deliver_retries++;
            break;
        }

        if ((uint32_t)(now_ms - s.state_ms) >=
            DECISION_RECOVER_MS) {

            if (g_decision_status.deliver_retries <
                DECISION_DELIVER_RETRY_LIMIT) {
                plan_deliver_route();
                enter_state(DECISION_DELIVER_GO, now_ms);
            }
            else if (s.deliver_backoffs <
                     DECISION_DELIVER_MAX_BACKOFFS) {
                s.deliver_backoffs++;
                enter_state(DECISION_DELIVER_BACKOFF, now_ms);
            }
            else {
                /* 连续多轮回退仍无法到达，放弃当前货物并升围挡脱困，避免死锁。 */
                s.holding_cargo = 0U;
                s.deliver_backoffs = 0U;
                g_decision_status.deliver_retries = 0U;
                begin_recover(now_ms);
            }
        }
        break;

    case DECISION_DELIVER_BACKOFF:
        if (s.entered) {
            s.entered = 0U;

            Motion_Distance(-DECISION_DELIVER_BACKOFF_MM,
                            DECISION_DELIVER_BACK_SPEED_MM_S,
                            now_ms);
            break;
        }

        if (result == MOTION_DONE || result == MOTION_BLOCKED) {
            g_decision_status.deliver_retries = 0U;
            plan_deliver_route();
            enter_state(DECISION_DELIVER_GO, now_ms);
        }
        break;

    case DECISION_RECOVER:
        if (s.entered) {
            s.entered = 0U;
            s.cmd_started = 0U;
            Motion_Stop();
            g_decision_status.recover_count++;
            break;
        }

        if (s.enclosure_down && !s.holding_cargo) {
            /* 若异常进入恢复时围挡仍放下，必须先升起再回到搜索。 */
            if (!s.cmd_started) {
                if (Motion_Enclosure(ENCLOSURE_UP, now_ms)) {
                    s.cmd_started = 1U;
                    s.state_ms = now_ms;
                }
                else if ((uint32_t)(now_ms - s.state_ms) >=
                         DECISION_ENCLOSURE_TIMEOUT_MS) {
                    begin_search(now_ms);
                }
                break;
            }

            if (result == MOTION_DONE) {
                s.enclosure_down = 0U;
                begin_search(now_ms);
            }
            else if ((uint32_t)(now_ms - s.state_ms) >=
                     DECISION_ENCLOSURE_TIMEOUT_MS) {
                begin_search(now_ms);
            }
            break;
        }

        if ((uint32_t)(now_ms - s.state_ms) >=
            DECISION_RECOVER_MS) {
            begin_search(now_ms);
        }
        break;

    case DECISION_SPREAD_CHECK:
    {
        Pose reference;
        const CommVisionFrame *frame =
            vision_for_decision(now_ms, &reference);

        if (s.entered) {
            s.entered = 0U;
        }

        if (!frame) {
            if ((uint32_t)(now_ms - s.state_ms) >=
                DECISION_SPREAD_VISION_TIMEOUT_MS) {
                begin_search(now_ms);
            }
            break;
        }

        if (!select_spread_candidate(frame, reference)) {
            begin_search(now_ms);
            break;
        }

        if (s.spread_attempts >= DECISION_SPREAD_MAX_ATTEMPTS) {
            begin_search(now_ms);
            break;
        }

        s.spread_attempts++;
        s.sweep_step = 0U;
        enter_state(DECISION_SPREAD_SWEEP, now_ms);
        break;
    }

    case DECISION_SPREAD_SWEEP:
    {
        Pose reference;

        if (s.entered) {
            s.entered = 0U;
            s.sweep_step = (uint8_t)SWEEP_STEP_LOWER;
            s.sweep_aborted = 0U;
            s.cmd_started = 0U;
            s.state_ms = now_ms;
        }

        /* 场地中心的开局推散使用固定坐标，视觉推散须持续收到有效帧；
         * 正在执行收尾升围挡时不再打断。 */
        if (s.target_type != 0xFFU &&
            s.sweep_aborted == 0U &&
            s.sweep_step != (uint8_t)SWEEP_STEP_RAISE &&
            !vision_for_decision(now_ms, &reference)) {

            sweep_abort(1U, now_ms);
            break;
        }

        /* 围挡升降步检查返回值并带超时保护，避免舵机忙时丢命令直接跳步。 */
        if (s.sweep_step == (uint8_t)SWEEP_STEP_LOWER ||
            s.sweep_step == (uint8_t)SWEEP_STEP_RAISE) {

            const uint8_t target =
                (s.sweep_step == (uint8_t)SWEEP_STEP_LOWER) ?
                ENCLOSURE_DOWN : ENCLOSURE_UP;

            if (!s.cmd_started) {
                if (Motion_Enclosure(target, now_ms)) {
                    s.cmd_started = 1U;
                    s.state_ms = now_ms;

                    if (target == ENCLOSURE_DOWN) {
                        s.enclosure_down = 1U;
                    }
                }
                else if ((uint32_t)(now_ms - s.state_ms) >=
                         DECISION_ENCLOSURE_TIMEOUT_MS) {

                    if (target == ENCLOSURE_DOWN) {
                        begin_search(now_ms);
                    } else {
                        begin_recover(now_ms);
                    }
                }
                break;
            }

            if (result == MOTION_DONE) {
                if (target == ENCLOSURE_UP) {
                    s.enclosure_down = 0U;

                    if (s.sweep_aborted == 2U) {
                        begin_recover(now_ms);
                        break;
                    }

                    if (s.sweep_aborted == 1U) {
                        begin_search(now_ms);
                        break;
                    }
                }

                s.sweep_step++;
                s.cmd_started = 0U;
                s.state_ms = now_ms;

                if (s.sweep_step >= (uint8_t)SWEEP_STEP_COUNT) {
                    begin_search(now_ms);
                }
                else {
                    spread_sweep_start_motion_step(now_ms);
                }
            }
            else if ((uint32_t)(now_ms - s.state_ms) >=
                     DECISION_ENCLOSURE_TIMEOUT_MS) {

                Motion_Stop();

                if (target == ENCLOSURE_DOWN) {
                    sweep_abort(1U, now_ms);
                } else {
                    begin_recover(now_ms);
                }
            }

            break;
        }

        if (result == MOTION_DONE) {
            s.sweep_step++;
            s.cmd_started = 0U;
            s.state_ms = now_ms;

            if (s.sweep_step >= (uint8_t)SWEEP_STEP_COUNT) {
                begin_search(now_ms);
            }
            else if (s.sweep_step !=
                     (uint8_t)SWEEP_STEP_RAISE) {
                spread_sweep_start_motion_step(now_ms);
            }
            else if (Motion_Enclosure(ENCLOSURE_UP, now_ms)) {
                s.cmd_started = 1U;
            }
        }
        else if (result == MOTION_BLOCKED) {
            sweep_abort(0U, now_ms);
        }

        break;
    }

    default:
        /* 任何未知状态都回到搜索，不设终态。 */
        begin_search(now_ms);
        break;
    }

    update_status(now_ms);
}
/* 主机检查：最简决策机的完整状态流。
 * 用假的 Pose/视觉通信/Motion/Startup 驱动，Field 用真实配置。 */
#include "decision.h"
#include "field_config.h"
#include "comm_nano.h"
#include "motion.h"
#include "pose.h"
#include "startup.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    CMD_NONE = 0,
    CMD_POINT,
    CMD_TURN,
    CMD_DISTANCE,
    CMD_ENCLOSURE
};

static Pose g_pose;
static CommVisionFrame g_frame;
static Pose g_frame_reference;
static MotionResult g_result;
static uint8_t g_startup_done;
static uint8_t g_startup_blocked;
static uint8_t g_enclosure_reject;

static int g_cmd_kind;
static Pose g_cmd_point;
static float g_cmd_amount;
static uint8_t g_cmd_enclosure;
static uint32_t g_cmd_count;

static void reset_fake(void)
{
    memset(&g_frame, 0, sizeof g_frame);
    g_pose = (Pose){600.0f, 0.0f, 0.0f};
    g_result = MOTION_IDLE;
    g_startup_done = 0U;
    g_startup_blocked = 0U;
    g_enclosure_reject = 0U;
    g_cmd_kind = CMD_NONE;
    g_cmd_point = (Pose){0.0f, 0.0f, 0.0f};
    g_cmd_amount = 0.0f;
    g_cmd_enclosure = 0U;
    g_cmd_count = 0U;
}

Pose Pose_Get(void) { return g_pose; }
const CommVisionFrame *comm_frame(void) { return &g_frame; }
uint8_t Pose_VisionReference(const CommVisionFrame *frame, Pose *reference)
{
    if (frame != &g_frame || !frame->generation) return 0U;
    *reference = g_frame_reference;
    return 1U;
}
uint8_t Startup_Done(void) { return g_startup_done; }
uint8_t Startup_Blocked(void) { return g_startup_blocked; }

static void publish_block(uint32_t now, uint8_t type, float x_mm, float y_mm)
{
    const float dx = x_mm - g_pose.x_mm, dy = y_mm - g_pose.y_mm;
    const float c = cosf(g_pose.theta_rad), sn = sinf(g_pose.theta_rad);
    g_frame.targets[0] = (CommVisionTarget){type,
        (int16_t)lroundf(c * dx + sn * dy), (int16_t)lroundf(-sn * dx + c * dy), 0};
    g_frame.count = 1U;
    g_frame.generation++;
    g_frame.rx_ms = now;
    g_frame_reference = g_pose;
}

void Motion_Point(float x_mm, float y_mm, float speed_mm_s, uint32_t now_ms)
{
    (void)speed_mm_s;
    (void)now_ms;
    g_cmd_kind = CMD_POINT;
    g_cmd_point = (Pose){x_mm, y_mm, 0.0f};
    g_cmd_count++;
    g_result = MOTION_RUNNING;
}

void Motion_Turn(float signed_rad, float rate_rad_s, uint32_t now_ms)
{
    (void)rate_rad_s;
    (void)now_ms;
    g_cmd_kind = CMD_TURN;
    g_cmd_amount = signed_rad;
    g_cmd_count++;
    g_result = MOTION_RUNNING;
}

void Motion_TurnTuned(float signed_rad, float rate_rad_s, float gain,
                      uint32_t min_budget_ms, uint32_t now_ms)
{
    (void)gain;
    (void)min_budget_ms;
    Motion_Turn(signed_rad, rate_rad_s, now_ms);
}

void Motion_Distance(float signed_mm, float speed_mm_s, uint32_t now_ms)
{
    (void)speed_mm_s;
    (void)now_ms;
    g_cmd_kind = CMD_DISTANCE;
    g_cmd_amount = signed_mm;
    g_cmd_count++;
    g_result = MOTION_RUNNING;
}

uint8_t Motion_Enclosure(uint8_t target, uint32_t now_ms)
{
    (void)now_ms;
    if (g_enclosure_reject) {
        return 0U;
    }
    g_cmd_kind = CMD_ENCLOSURE;
    g_cmd_enclosure = target;
    g_cmd_count++;
    g_result = MOTION_RUNNING;
    return 1U;
}

MotionResult Motion_GetResult(void) { return g_result; }
void Motion_Stop(void) { g_result = MOTION_IDLE; }

static void finish_point(void)
{
    g_pose.x_mm = g_cmd_point.x_mm;
    g_pose.y_mm = g_cmd_point.y_mm;
    g_result = MOTION_DONE;
}

static void finish_turn(void)
{
    g_pose.theta_rad = remainderf(g_pose.theta_rad + g_cmd_amount,
                                  2.0f * FIELD_PI);
    g_result = MOTION_DONE;
}

static void finish_distance(void)
{
    g_pose.x_mm += g_cmd_amount * cosf(g_pose.theta_rad);
    g_pose.y_mm += g_cmd_amount * sinf(g_pose.theta_rad);
    g_result = MOTION_DONE;
}

static void finish_enclosure(void) { g_result = MOTION_DONE; }

static void assert_near(float actual, float expected, float tol)
{
    assert(fabsf(actual - expected) <= tol);
}

int main(void)
{
    uint32_t now = 0U;
    const DecisionStatus *st;
    const uint8_t own_upper = (FIELD_OWN_SIDE == FIELD_SIDE_UPPER);
    const float drop_x = own_upper ? -150.0f : 150.0f;
    const float drop_y = own_upper ? 1124.0f : -1124.0f;
    const float drop_theta = own_upper ? (FIELD_PI * 0.5f) : (-FIELD_PI * 0.5f);
    Field_Init(FIELD_OWN_SIDE);

    /* 1. 从开局超时进入搜索，扫描中选中普通块。 */
    reset_fake();
    Decision_Init(now - 30000U);
    Decision_Step(now); /* 接管，进入原地扫描 */
    st = Decision_GetStatus();
    assert(Decision_Active());
    assert(st->state == DECISION_SEARCH_SCAN);

    now += 10U;
    Decision_Step(now); /* 发 360° 逆时针转 */
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, 2.0f * FIELD_PI, 0.01f);

    const float block_x = 960.0f, block_y = 270.0f;
    now += 120U;
    publish_block(now, 0U, block_x, block_y);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_SETTLE);
    assert(st->target_type == 0U);
    assert(g_result == MOTION_IDLE);

    now += 150U;
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_SETTLE); /* 停车前的坐标不能推动作。 */
    publish_block(now, 0U, block_x, block_y);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_ALIGN);
    Decision_Step(++now);
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, atan2f(270.0f, 360.0f), 0.001f);
    finish_turn();
    Decision_Step(++now);
    assert(st->state == DECISION_CAPTURE_SETTLE);
    now += 150U;
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_SETTLE); /* 转向前的帧不能用来直走。 */
    publish_block(now, 0U, block_x, block_y);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_GO);
    Decision_Step(++now);
    assert(g_cmd_kind == CMD_DISTANCE);
    assert_near(g_cmd_amount, 250.0f, 0.01f);
    finish_distance();
    Decision_Step(++now);

    now += 150U;
    publish_block(now, 0U, block_x, block_y);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_GO);
    Decision_Step(++now);
    assert(g_cmd_kind == CMD_DISTANCE);
    assert_near(g_cmd_amount, 100.0f, 0.01f);
    finish_distance();
    Decision_Step(++now);

    now += 150U;
    publish_block(now, 0U, block_x, block_y);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_LOWER);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_ENCLOSURE);
    assert(g_cmd_enclosure == ENCLOSURE_DOWN);

    finish_enclosure();
    now += 10U;
    Decision_Step(now); /* 捕获完成，去投放 */
    assert(st->state == DECISION_DELIVER_GO);
    assert(st->holding_cargo == 1U);
    assert(st->capture_count == 1U);

    now += 10U;
    Decision_Step(now); /* 发投放停靠点 */
    assert(g_cmd_kind == CMD_POINT);
    assert_near(g_cmd_point.x_mm, drop_x, 0.02f);
    assert_near(g_cmd_point.y_mm, drop_y, 0.02f);

    /* 2. 投放途中受阻：保持货物，先原地重试，不 search。 */
    g_result = MOTION_BLOCKED;
    now += 10U;
    Decision_Step(now);
    assert(st->state == DECISION_DELIVER_RETRY);
    assert(st->holding_cargo == 1U);

    now += 10U;
    Decision_Step(now); /* 清 entered + Motion_Stop */
    assert(st->deliver_retries == 1U);
    now += 300U;
    Decision_Step(now); /* 重试投放 */
    assert(st->state == DECISION_DELIVER_GO);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_POINT);
    assert_near(g_cmd_point.x_mm, drop_x, 0.02f);

    finish_point();
    now += 10U;
    Decision_Step(now); /* 到投放点，转向区内 */
    assert(st->state == DECISION_DELIVER_ALIGN);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, remainderf(drop_theta - g_pose.theta_rad, 2.0f * FIELD_PI), 0.02f);

    finish_turn();
    now += 10U;
    Decision_Step(now);
    assert(st->state == DECISION_DELIVER_SETTLE);

    now += 10U;
    Decision_Step(now);
    now += 150U;
    Decision_Step(now);
    assert(st->state == DECISION_DELIVER_RAISE);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_ENCLOSURE);
    assert(g_cmd_enclosure == ENCLOSURE_UP);

    finish_enclosure();
    now += 10U;
    Decision_Step(now); /* 投放成功，普通块计数并解锁 */
    assert(st->state == DECISION_DELIVER_REVERSE);
    assert(st->holding_cargo == 0U);
    assert(st->deliver_count == 1U);
    assert(st->normal_delivered == 1U);
    assert(st->unlocked == 1U);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_DISTANCE);
    assert_near(g_cmd_amount, -300.0f, 0.01f);

    finish_distance();
    now += 10U;
    Decision_Step(now);
    assert(st->state == DECISION_DELIVER_TURN);

    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, FIELD_PI, 0.01f);

    finish_turn();
    now += 10U;
    Decision_Step(now); /* 转身完成，在当前位置进入扫描 */
    assert(st->state == DECISION_SEARCH_SCAN);

    /* 3. 已投成普通块后，伤员块允许被选中。 */
    now += 10U;
    Decision_Step(now);
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, 2.0f * FIELD_PI, 0.01f);
    now += 140U;
    publish_block(now, 2U, 600.0f, 900.0f);
    Decision_Step(now);
    assert(st->state == DECISION_CAPTURE_SETTLE);
    assert(st->target_type == 2U);

    /* 4. 未投成普通块前，核心块不得被选中。 */
    reset_fake();
    Decision_Init(2000U - 30000U);
    publish_block(2000U, 1U, 900.0f, 0.0f);
    Decision_Step(2000U); /* 接管 */
    Decision_Step(2010U); /* 发扫描转 */
    Decision_Step(2200U); /* 看到核心块，但未解锁，不抓 */
    st = Decision_GetStatus();
    assert(st->state == DECISION_SEARCH_SCAN);
    finish_turn();
    Decision_Step(2210U); /* 转满一圈，在当前位置继续 */
    assert(st->state == DECISION_SEARCH_SCAN);
    Decision_Step(2220U);
    assert(g_cmd_kind == CMD_TURN);
    assert_near(g_cmd_amount, 2.0f * FIELD_PI, 0.01f);

    /* 5. 扫描受阻：停车等待后重试。 */
    g_result = MOTION_BLOCKED;
    Decision_Step(2320U);
    assert(st->state == DECISION_RECOVER);
    Decision_Step(2330U);
    assert(st->recover_count == 1U);
    Decision_Step(2620U);
    assert(st->state == DECISION_SEARCH_SCAN);

    /* 6. 开局一直不 Done：30 s 超时兜底接管。 */
    reset_fake();
    g_startup_done = 0U;
    Decision_Init(4000U);
    Decision_Step(4000U + 29999U);
    st = Decision_GetStatus();
    assert(!Decision_Active());
    assert(st->state == DECISION_WAIT_STARTUP);
    Decision_Step(4000U + 30000U);
    assert(Decision_Active());
    assert(st->state == DECISION_SEARCH_SCAN);

    /* 7. 围取前进中断流，停止底盘并进入恢复。 */
    reset_fake();
    Decision_Init(5000U - 30000U);
    Decision_Step(5000U);
    Decision_Step(5010U);
    publish_block(5120U, 0U, 950.0f, 0.0f);
    Decision_Step(5120U);
    publish_block(5270U, 0U, 950.0f, 0.0f);
    Decision_Step(5270U);
    Decision_Step(5280U);
    assert(g_cmd_kind == CMD_DISTANCE && g_result == MOTION_RUNNING);
    Decision_Step(5770U);
    assert(g_result == MOTION_IDLE && st->state == DECISION_RECOVER);

    /* 围挡还未下放时收到故障帧，旧目标不能再触发下放。 */
    reset_fake();
    Decision_Init(6000U - 30000U);
    Decision_Step(6000U);
    Decision_Step(6010U);
    publish_block(6120U, 0U, 700.0f, 0.0f);
    Decision_Step(6120U);
    publish_block(6270U, 0U, 700.0f, 0.0f);
    Decision_Step(6270U);
    assert(st->state == DECISION_CAPTURE_LOWER);
    g_frame.count = 0xFFU;
    g_frame.rx_ms = 6280U;
    Decision_Step(6280U);
    assert(st->state == DECISION_RECOVER && g_cmd_kind != CMD_ENCLOSURE);

    /* 8. 推散路径检查匹配实际扫动 + 推散受阻/舵机忙时必须先升起围挡再搜索。 */
    reset_fake();
    g_pose = (Pose){-424.26407f, 424.26407f, -FIELD_PI * 0.25f};
    g_startup_done = 1U;
    Decision_Init(7000U);
    Decision_Step(7000U);
    st = Decision_GetStatus();
    assert(st->state == DECISION_SPREAD_SWEEP);
    /* 舵机忙时拒绝降落，不能误跳到下一步。 */
    g_enclosure_reject = 1U;
    Decision_Step(7010U);
    assert(g_cmd_kind == CMD_NONE && st->state == DECISION_SPREAD_SWEEP);
    g_enclosure_reject = 0U;
    Decision_Step(7020U);
    assert(g_cmd_kind == CMD_ENCLOSURE && g_cmd_enclosure == ENCLOSURE_DOWN);
    finish_enclosure();
    Decision_Step(7030U); /* ALIGN */
    assert(g_cmd_kind == CMD_TURN);
    finish_turn();
    Decision_Step(7040U); /* FWD */
    assert(g_cmd_kind == CMD_DISTANCE);
    assert_near(g_cmd_amount, 700.0f, 0.01f);
    /* 前进推散中途受阻，且舵机先忙一次：绝不能拖着围挡直接进 SEARCH_SCAN！ */
    g_result = MOTION_BLOCKED;
    g_enclosure_reject = 1U;
    Decision_Step(7050U);
    assert(st->state == DECISION_SPREAD_SWEEP);
    Decision_Step(7060U);
    assert(st->state == DECISION_SPREAD_SWEEP);
    g_enclosure_reject = 0U;
    Decision_Step(7070U);
    assert(g_cmd_kind == CMD_ENCLOSURE && g_cmd_enclosure == ENCLOSURE_UP);
    finish_enclosure();
    Decision_Step(7080U);
    assert(st->state == DECISION_SEARCH_SCAN);

    /* 9. 投放绕行：在己方安置区侧面抓块，直线会穿越安置区，必须先走安全过渡点再投放。 */
    reset_fake();
    Field_Init(FIELD_SIDE_LOWER);
    g_pose = (Pose){-450.0f, -1350.0f, 0.0f};
    Decision_Init(8000U - 30000U);
    Decision_Step(8000U);
    Decision_Step(8010U);
    publish_block(8120U, 0U, -350.0f, -1350.0f); /* 距车100mm，直接可落围挡 */
    Decision_Step(8120U);
    publish_block(8270U, 0U, -350.0f, -1350.0f);
    Decision_Step(8270U);
    assert(st->state == DECISION_CAPTURE_LOWER);
    Decision_Step(8280U);
    finish_enclosure();
    Decision_Step(8290U);
    assert(st->state == DECISION_DELIVER_GO);
    Decision_Step(8300U);
    /* 第一段必须先去 (-450, -850) 绕出己方安置区侧面，不能直飞 (150, -1124) 撞翻己方块。 */
    assert(g_cmd_kind == CMD_POINT);
    assert_near(g_cmd_point.x_mm, -450.0f, 0.02f);
    assert_near(g_cmd_point.y_mm, -850.0f, 0.02f);
    finish_point();
    Decision_Step(8310U);
    assert(st->state == DECISION_DELIVER_GO);
    Decision_Step(8320U);
    assert(g_cmd_kind == CMD_POINT);
    assert_near(g_cmd_point.x_mm, 150.0f, 0.02f);
    assert_near(g_cmd_point.y_mm, -1124.0f, 0.02f);

    /* 10. 投放永久受阻防死锁：连续回退上限后主动放货、升围挡并回到搜索。 */
    uint32_t t_dl = 8330U;
    for (int cycle = 0; cycle < 3; ++cycle) {
        for (int r = 0; r < 3; ++r) {
            g_result = MOTION_BLOCKED;
            Decision_Step(t_dl); t_dl += 10U;
            assert(st->state == DECISION_DELIVER_RETRY);
            Decision_Step(t_dl); t_dl += 310U;
            Decision_Step(t_dl); t_dl += 10U;
            if (r < 2) {
                assert(st->state == DECISION_DELIVER_GO);
                Decision_Step(t_dl); t_dl += 10U;
            }
        }
        if (cycle < 2) {
            assert(st->state == DECISION_DELIVER_BACKOFF);
            Decision_Step(t_dl); t_dl += 10U;
            assert(g_cmd_kind == CMD_DISTANCE && g_cmd_amount < 0.0f);
            finish_distance();
            Decision_Step(t_dl); t_dl += 10U;
            assert(st->state == DECISION_DELIVER_GO);
            Decision_Step(t_dl); t_dl += 10U;
        }
    }
    assert(st->state == DECISION_RECOVER && st->holding_cargo == 0U);
    Decision_Step(t_dl); t_dl += 10U; /* entered */
    Decision_Step(t_dl); t_dl += 10U; /* 升起围挡 */
    assert(g_cmd_kind == CMD_ENCLOSURE && g_cmd_enclosure == ENCLOSURE_UP);
    finish_enclosure();
    Decision_Step(t_dl);
    assert(st->state == DECISION_SEARCH_SCAN);

    /* 11. 开局进场受阻立即接管（不傻等 30s 超时）并跳过开局推散直接搜索。 */
    reset_fake();
    Field_Init(FIELD_OWN_SIDE);
    g_startup_blocked = 1U;
    Decision_Init(10000U);
    Decision_Step(15000U);
    assert(Decision_Active());
    assert(st->state == DECISION_SEARCH_SCAN);

    puts("decision host check passed: relative capture, sweep safety, deliver detour, anti-deadlock, startup blocked");
    return 0;
}

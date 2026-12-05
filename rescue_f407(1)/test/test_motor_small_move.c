/** @file test_motor_small_move.c
 *  @brief 电机单次短距离移动自检实现（仅测试构建，≤3 cm）。
 *
 *  设计约束：
 *  - 只依赖 BoardWheels，不启动运动/开局/舵机，不读 IMU。
 *  - 两轮都使能确认后才下发速度；任何失败先 Set(0,0) 再失能。
 *  - 距离用两轮累计角估算，达到约 8.5 mm 即停；另有 1.5 s 硬超时，
 *    按 15 mm/s 估算最多前进约 20 mm，留出 3 cm 内的余量。
 *  - 一次性动作，进入 FINISH 后不再发速度命令。
 */
#include "test_motor_small_move.h"
#include "board_wheels.h"
#include <math.h>
#include <string.h>

#define MOVE_SPEED_MM_S      15.0f
#define TARGET_DEG           15.0f  /* 15° ≈ 8.5 mm（轮径 65 mm） */
#define MOVE_TIMEOUT_MS      1500U  /* 15 mm/s × 1.5 s ≈ 22.5 mm 上限 */
#define ENABLE_RETRY_MS      1000U
#define ENABLE_MAX_RETRIES   3U
#define FEEDBACK_WAIT_MS     500U
#define STOP_SETTLE_MS       500U
#define WHEEL_DIAMETER_MM    65.0f

typedef enum {
    SM_WAIT_ENABLE = 0,
    SM_WAIT_BASELINE,
    SM_MOVE,
    SM_STOPPING,
    SM_FINISH
} SmallMoveState;

/* stop_reason：0=无，1=到目标角，2=移动超时，3=使能失败，4=无位置反馈。 */
enum { STOP_NONE = 0, STOP_TARGET = 1, STOP_TIMEOUT = 2,
       STOP_ENABLE_FAIL = 3, STOP_NO_FEEDBACK = 4 };

volatile TestMotorSmallMoveTelemetry g_test_motor_small_move;

static SmallMoveState s_state;
static uint32_t s_state_ms;
static uint32_t s_move_ms;
static uint32_t s_retries;
static uint8_t s_enable_requested;
static float s_base_deg[2];

static void enter(SmallMoveState next, uint32_t now_ms)
{
    s_state = next;
    s_state_ms = now_ms;
}

void TestMotorSmallMove_Init(uint32_t now_ms)
{
    TestMotorSmallMoveTelemetry *t = (TestMotorSmallMoveTelemetry *)&g_test_motor_small_move;
    memset(t, 0, sizeof *t);
    t->magic = TEST_MOTOR_MOVE_MAGIC;

    BoardWheels_Init();
    s_retries = 0U;
    s_enable_requested = 0U;
    s_move_ms = now_ms;
    enter(SM_WAIT_ENABLE, now_ms);
}

void TestMotorSmallMove_Tick(uint32_t now_ms)
{
    TestMotorSmallMoveTelemetry *t = (TestMotorSmallMoveTelemetry *)&g_test_motor_small_move;
    float deg[2] = {0.0f, 0.0f};
    uint32_t rx_ms[2] = {0U, 0U};
    uint8_t feedback_ok;

    BoardWheels_Tick(now_ms);
    feedback_ok = BoardWheels_Feedback(deg, rx_ms);

    t->loops++;
    t->now_ms = now_ms;
    t->state = (uint32_t)s_state;
    t->enable_retries = s_retries;
    t->feedback_ok = feedback_ok;
    t->enabled = BoardWheels_Enabled();
    t->enable_failed = BoardWheels_EnableFailed();
    if (feedback_ok) {
        t->deg[0] = deg[0];
        t->deg[1] = deg[1];
        t->delta[0] = deg[0] - s_base_deg[0];
        t->delta[1] = deg[1] - s_base_deg[1];
        t->distance_mm = (fabsf(t->delta[0]) + fabsf(t->delta[1])) * 0.5f *
                         (3.14159265f * WHEEL_DIAMETER_MM / 360.0f);
    }
    t->elapsed_ms = now_ms - s_move_ms;

    switch (s_state) {
    case SM_WAIT_ENABLE:
        if (!s_enable_requested) {
            /* 首次立即请求；失败后先冷却再重试。 */
            if ((s_retries > 0U) &&
                ((uint32_t)(now_ms - s_state_ms) < ENABLE_RETRY_MS)) {
                break;
            }
            BoardWheels_Enable(1U);
            s_enable_requested = 1U;
            break;
        }
        if (BoardWheels_Enabled()) {
            enter(SM_WAIT_BASELINE, now_ms);
        } else if (BoardWheels_EnableFailed()) {
            BoardWheels_Set(0.0f, 0.0f);
            s_enable_requested = 0U;
            s_retries++;
            if (s_retries >= ENABLE_MAX_RETRIES) {
                t->stop_reason = STOP_ENABLE_FAIL;
                enter(SM_FINISH, now_ms);
            } else {
                /* BoardWheels_Enable 在失败后允许重新使能。 */
                enter(SM_WAIT_ENABLE, now_ms);
            }
        }
        break;

    case SM_WAIT_BASELINE:
        /* 等两轮位置查询都回来再记基线；拿不到就不动，避免盲目开环。 */
        if (feedback_ok) {
            s_base_deg[0] = deg[0];
            s_base_deg[1] = deg[1];
            s_move_ms = now_ms;
            BoardWheels_Set(MOVE_SPEED_MM_S, MOVE_SPEED_MM_S);
            enter(SM_MOVE, now_ms);
        } else if ((uint32_t)(now_ms - s_state_ms) >= FEEDBACK_WAIT_MS) {
            t->stop_reason = STOP_NO_FEEDBACK;
            enter(SM_FINISH, now_ms);
        }
        break;

    case SM_MOVE:
        BoardWheels_Set(MOVE_SPEED_MM_S, MOVE_SPEED_MM_S);
        if (BoardWheels_EnableFailed()) {
            BoardWheels_Set(0.0f, 0.0f);
            t->stop_reason = STOP_ENABLE_FAIL;
            enter(SM_STOPPING, now_ms);
        } else if (feedback_ok &&
                   (fabsf(t->delta[0]) >= TARGET_DEG || fabsf(t->delta[1]) >= TARGET_DEG)) {
            BoardWheels_Set(0.0f, 0.0f);
            t->stop_reason = STOP_TARGET;
            enter(SM_STOPPING, now_ms);
        } else if ((uint32_t)(now_ms - s_move_ms) >= MOVE_TIMEOUT_MS) {
            BoardWheels_Set(0.0f, 0.0f);
            t->stop_reason = STOP_TIMEOUT;
            enter(SM_STOPPING, now_ms);
        }
        break;

    case SM_STOPPING:
        /* 先确认停止事务有机会下发，再失能释放电机。 */
        if ((uint32_t)(now_ms - s_state_ms) >= STOP_SETTLE_MS) {
            BoardWheels_Enable(0U);
            enter(SM_FINISH, now_ms);
        }
        break;

    case SM_FINISH:
    default:
        /* 不再下发任何速度；继续 Tick 只为让停止/失能事务收尾。 */
        break;
    }
}

/** @file test_wheel_zero.c
 *  @brief 单轮零目标显式停止的实板自检（仅测试构建）。
 *
 *  动作：两轮 15 mm/s 前进约 250 ms；随后左轮目标置零、右轮保持 15 mm/s
 *  约 400 ms。通过判据是左轮在切换后几乎不再转、右轮继续转。总位移约
 *  1 cm，动作结束立即停止并失能，不重复。
 *
 *  上电先发一条不运动的版本查询并调用统一 UART 错误回调，验证 USART2
 *  错误标志能被主循环取走并恢复；然后才进入单轮零目标动作。
 *  本测试只验证 BoardWheels/BoardMotor 的执行层，不进入运动/开局。
 */
#include "test_wheel_zero.h"
#include "board_wheels.h"
#include "board_motor.h"
#include "usart.h"
#include <math.h>
#include <string.h>

#define MOVE_SPEED_MM_S      15.0f
#define MOVE_BOTH_MS         250U
#define LEFT_ZERO_MS         400U
#define MOVE_TIMEOUT_MS     1500U
#define ENABLE_RETRY_MS     1000U
#define ENABLE_MAX_RETRIES     3U
#define FEEDBACK_WAIT_MS     500U

/* 15 mm/s、400 ms 约等于 10.6°；左轮若没停住也会接近这个值。 */
#define LEFT_MAX_DELTA_DEG    4.0f
#define RIGHT_MIN_DELTA_DEG   5.0f

typedef enum {
    WZ_WAIT_ENABLE = 0,
    WZ_WAIT_BASELINE,
    WZ_MOVE_BOTH,
    WZ_LEFT_ZERO,
    WZ_FINISH
} WheelZeroState;

enum {
    WZ_NONE = 0,
    WZ_PASS = 1,
    WZ_ENABLE_FAIL = 2,
    WZ_NO_FEEDBACK = 3,
    WZ_LEFT_NOT_STOPPED = 4,
    WZ_RIGHT_NOT_MOVING = 5,
    WZ_TIMEOUT = 6
};

volatile TestWheelZeroTelemetry g_test_wheel_zero;

static WheelZeroState s_state;
static uint32_t s_state_ms;
static uint32_t s_move_ms;
static uint32_t s_retries;
static uint8_t s_enable_requested;
static float s_base_deg[2];
static float s_trans_deg[2];

static void enter(WheelZeroState next, uint32_t now_ms)
{
    s_state = next;
    s_state_ms = now_ms;
}

static void finish(uint32_t reason, uint32_t now_ms)
{
    BoardWheels_Set(0.0f, 0.0f);
    BoardWheels_Enable(0U);
    g_test_wheel_zero.stop_reason = reason;
    enter(WZ_FINISH, now_ms);
}

/* 不动电机：发一条版本查询后立刻调用统一 UART 错误回调，验证 USART2 分支
 * 置错、主循环可取走并 Cancel 恢复；随后正常进入单轮零目标测试。 */
static void error_probe(void)
{
    uint8_t cmd[3] = {1U, 0x1FU, 0x6BU};

    g_test_wheel_zero.error_injected = 0U;
    g_test_wheel_zero.error_seen = 0U;
    if (BoardMotor_Start(cmd, (uint16_t)sizeof cmd, 7U) == 0U) return;

    g_test_wheel_zero.error_injected = 1U;
    HAL_UART_ErrorCallback(&huart2);
    g_test_wheel_zero.error_seen = BoardMotor_TakeError();
    BoardMotor_Cancel();
}

void TestWheelZero_Init(uint32_t now_ms)
{
    TestWheelZeroTelemetry *t = (TestWheelZeroTelemetry *)&g_test_wheel_zero;

    memset(t, 0, sizeof *t);
    t->magic = TEST_WHEEL_ZERO_MAGIC;

    BoardWheels_Init();
    error_probe();
    s_retries = 0U;
    s_enable_requested = 0U;
    s_move_ms = now_ms;
    enter(WZ_WAIT_ENABLE, now_ms);
}

void TestWheelZero_Tick(uint32_t now_ms)
{
    TestWheelZeroTelemetry *t = (TestWheelZeroTelemetry *)&g_test_wheel_zero;
    float deg[2] = {0.0f, 0.0f};
    uint32_t rx_ms[2] = {0U, 0U};
    uint8_t feedback_ok;

    BoardWheels_Tick(now_ms);
    feedback_ok = BoardWheels_Feedback(deg, rx_ms);

    t->loops++;
    t->now_ms = now_ms;
    t->state = (uint32_t)s_state;
    t->enabled = BoardWheels_Enabled();
    t->enable_failed = BoardWheels_EnableFailed();
    t->feedback_ok = feedback_ok;
    t->enable_retries = s_retries;
    if (feedback_ok) {
        t->base_deg[0] = s_base_deg[0];
        t->base_deg[1] = s_base_deg[1];
        t->trans_deg[0] = s_trans_deg[0];
        t->trans_deg[1] = s_trans_deg[1];
        t->final_deg[0] = deg[0];
        t->final_deg[1] = deg[1];
    }

    switch (s_state) {
    case WZ_WAIT_ENABLE:
        if (!s_enable_requested) {
            if ((s_retries > 0U) &&
                ((uint32_t)(now_ms - s_state_ms) < ENABLE_RETRY_MS)) {
                break;
            }
            BoardWheels_Enable(1U);
            s_enable_requested = 1U;
            break;
        }
        if (BoardWheels_Enabled()) {
            enter(WZ_WAIT_BASELINE, now_ms);
        } else if (BoardWheels_EnableFailed()) {
            BoardWheels_Set(0.0f, 0.0f);
            s_enable_requested = 0U;
            s_retries++;
            if (s_retries >= ENABLE_MAX_RETRIES) {
                finish(WZ_ENABLE_FAIL, now_ms);
            } else {
                enter(WZ_WAIT_ENABLE, now_ms);
            }
        }
        break;

    case WZ_WAIT_BASELINE:
        if (feedback_ok) {
            s_base_deg[0] = deg[0];
            s_base_deg[1] = deg[1];
            s_move_ms = now_ms;
            BoardWheels_Set(MOVE_SPEED_MM_S, MOVE_SPEED_MM_S);
            enter(WZ_MOVE_BOTH, now_ms);
        } else if ((uint32_t)(now_ms - s_state_ms) >= FEEDBACK_WAIT_MS) {
            finish(WZ_NO_FEEDBACK, now_ms);
        }
        break;

    case WZ_MOVE_BOTH:
        if (BoardWheels_EnableFailed()) {
            finish(WZ_ENABLE_FAIL, now_ms);
        } else if ((uint32_t)(now_ms - s_move_ms) >= MOVE_TIMEOUT_MS) {
            finish(WZ_TIMEOUT, now_ms);
        } else if ((uint32_t)(now_ms - s_state_ms) >= MOVE_BOTH_MS) {
            if (!feedback_ok) {
                finish(WZ_NO_FEEDBACK, now_ms);
                break;
            }
            s_trans_deg[0] = deg[0];
            s_trans_deg[1] = deg[1];
            BoardWheels_Set(0.0f, MOVE_SPEED_MM_S);
            enter(WZ_LEFT_ZERO, now_ms);
        }
        break;

    case WZ_LEFT_ZERO:
        if (BoardWheels_EnableFailed()) {
            finish(WZ_ENABLE_FAIL, now_ms);
        } else if ((uint32_t)(now_ms - s_move_ms) >= MOVE_TIMEOUT_MS) {
            finish(WZ_TIMEOUT, now_ms);
        } else if ((uint32_t)(now_ms - s_state_ms) >= LEFT_ZERO_MS) {
            if (!feedback_ok) {
                finish(WZ_NO_FEEDBACK, now_ms);
                break;
            }
            t->left_stop_delta_deg = fabsf(deg[0] - s_trans_deg[0]);
            t->right_move_delta_deg = fabsf(deg[1] - s_trans_deg[1]);
            if (t->left_stop_delta_deg > LEFT_MAX_DELTA_DEG) {
                finish(WZ_LEFT_NOT_STOPPED, now_ms);
            } else if (t->right_move_delta_deg < RIGHT_MIN_DELTA_DEG) {
                finish(WZ_RIGHT_NOT_MOVING, now_ms);
            } else {
                finish(WZ_PASS, now_ms);
            }
        }
        break;

    case WZ_FINISH:
    default:
        /* 不再下发速度；继续 Tick 让停止/失能事务收尾。 */
        break;
    }
}

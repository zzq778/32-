/**
 * @file test_motor_broadcast.c
 * @brief X42S 两轮广播控制非阻塞台架测试实现。
 *
 * 手册 5.3.1：广播帧 = 00 AA + 总字节数 + 各电机完整命令 + 6B。
 * 运动命令默认只有地址 1 回 4 B 确认帧。
 *
 * 默认不转电机：停止 -> 使能 -> 停止 -> 失能。
 * TEST_MOTOR_BROADCAST_MOVE=1 时才插入 20 RPM / 300 ms 速度段。
 */
#include "test_motor_broadcast.h"
#include "board_motor.h"

/* 等围挡上电 UP 动作完成后，再动电机，避免同时拉电流。 */
#define BC_START_DELAY_MS   3500U
#define BC_RETRY_MS          100U
#define BC_TIMEOUT_MS        100U
/* 20 RPM、300 ms、65 mm 轮径约 15.6 mm，留足 3 cm 余量。 */
#define BC_MOVE_MS           300U
#define BC_SPEED_RPM          20U
#define BC_ACCEL              50U
#define BC_REPLY_LEN           4U

#define BC_FUNC_STOP        0xFEU
#define BC_FUNC_ENABLE      0xF3U
#define BC_FUNC_SPEED       0xF6U

typedef enum {
    BC_WAIT_START = 0,
    BC_STOP_TX,
    BC_STOP_WAIT,
    BC_ENABLE_TX,
    BC_ENABLE_WAIT,
    BC_SPEED_TX,
    BC_SPEED_WAIT,
    BC_SPEED_HOLD,
    BC_FINAL_STOP_TX,
    BC_FINAL_STOP_WAIT,
    BC_DISABLE_TX,
    BC_DISABLE_WAIT,
    BC_DONE
} BcPhase;

static BcPhase s_phase;
static uint32_t s_phase_ms;
static uint32_t s_wait_ms;
static uint8_t s_result;

/* 两条停止命令：地址 1、2，立即执行。 */
static uint16_t build_stop(uint8_t *out)
{
    out[0] = 1U; out[1] = 0xFEU; out[2] = 0x98U; out[3] = 0x00U; out[4] = 0x6BU;
    out[5] = 2U; out[6] = 0xFEU; out[7] = 0x98U; out[8] = 0x00U; out[9] = 0x6BU;
    return 10U;
}

/* 两条使能/失能命令：enable=1 使能，0 失能；同步标志 0。 */
static uint16_t build_enable(uint8_t *out, uint8_t enable)
{
    out[0] = 1U; out[1] = 0xF3U; out[2] = 0xABU;
    out[3] = enable; out[4] = 0x00U; out[5] = 0x6BU;
    out[6] = 2U; out[7] = 0xF3U; out[8] = 0xABU;
    out[9] = enable; out[10] = 0x00U; out[11] = 0x6BU;
    return 12U;
}

/* 两条速度命令：Emm 固件格式，速度单位 RPM，加速度 0..255 档。 */
static uint16_t build_speed(uint8_t *out)
{
    out[0] = 1U; out[1] = 0xF6U; out[2] = 0x00U;
    out[3] = (uint8_t)(BC_SPEED_RPM >> 8U);
    out[4] = (uint8_t)BC_SPEED_RPM;
    out[5] = BC_ACCEL; out[6] = 0x00U; out[7] = 0x6BU;

    out[8] = 2U; out[9] = 0xF6U; out[10] = 0x00U;
    out[11] = (uint8_t)(BC_SPEED_RPM >> 8U);
    out[12] = (uint8_t)BC_SPEED_RPM;
    out[13] = BC_ACCEL; out[14] = 0x00U; out[15] = 0x6BU;
    return 16U;
}

/* 广播运动命令默认只有地址 1 回 4 B：[01, 功能码, 02, 6B]。 */
static uint8_t reply_ok(const uint8_t *rx, uint16_t len, uint8_t func)
{
    return (uint8_t)((len == BC_REPLY_LEN) &&
                     (rx[0] == 0x01U) &&
                     (rx[1] == func) &&
                     (rx[2] == 0x02U) &&
                     (rx[3] == 0x6BU));
}

/* 等待回包或超时；返回 1 表示本笔事务结束。 */
static uint8_t wait_result(uint32_t now_ms, uint8_t func, uint8_t ok_bit)
{
    uint8_t rx[BOARD_MOTOR_RX_MAX];
    uint16_t len = 0U;

    if (BoardMotor_Poll(rx, (uint16_t)sizeof(rx), &len)) {
        if (reply_ok(rx, len, func)) {
            s_result |= ok_bit;
        }
        return 1U;
    }

    if ((uint32_t)(now_ms - s_wait_ms) >= BC_TIMEOUT_MS) {
        BoardMotor_Cancel();
        return 1U;
    }

    return 0U;
}

void TestMotorBroadcast_Init(uint32_t now_ms)
{
    BoardMotor_Init();
    s_phase = BC_WAIT_START;
    s_phase_ms = now_ms;
    s_wait_ms = now_ms;
    s_result = 0U;
}

void TestMotorBroadcast_Step(uint32_t now_ms)
{
    uint8_t cmds[16];
    uint16_t len;

    switch (s_phase) {
    case BC_WAIT_START:
        if ((uint32_t)(now_ms - s_phase_ms) >= BC_START_DELAY_MS) {
            s_phase = BC_STOP_TX;
            s_phase_ms = now_ms;
        }
        break;

    case BC_STOP_TX:
        if ((uint32_t)(now_ms - s_phase_ms) < BC_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        len = build_stop(cmds);
        if (!BoardMotor_IsBusy() &&
            (BoardMotor_StartBroadcast(cmds, len, BC_REPLY_LEN) != 0U)) {
            s_phase = BC_STOP_WAIT;
            s_wait_ms = now_ms;
        }
        break;

    case BC_STOP_WAIT:
        if (wait_result(now_ms, BC_FUNC_STOP, TEST_MOTOR_BC_STOP_OK)) {
            s_phase = BC_ENABLE_TX;
            s_phase_ms = now_ms;
        }
        break;

    case BC_ENABLE_TX:
        if ((uint32_t)(now_ms - s_phase_ms) < BC_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        len = build_enable(cmds, 1U);
        if (!BoardMotor_IsBusy() &&
            (BoardMotor_StartBroadcast(cmds, len, BC_REPLY_LEN) != 0U)) {
            s_phase = BC_ENABLE_WAIT;
            s_wait_ms = now_ms;
        }
        break;

    case BC_ENABLE_WAIT:
        if (wait_result(now_ms, BC_FUNC_ENABLE, TEST_MOTOR_BC_ENABLE_OK)) {
#if TEST_MOTOR_BROADCAST_MOVE
            s_phase = BC_SPEED_TX;
#else
            s_phase = BC_FINAL_STOP_TX;
#endif
            s_phase_ms = now_ms;
        }
        break;

    case BC_SPEED_TX:
        if ((uint32_t)(now_ms - s_phase_ms) < BC_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        len = build_speed(cmds);
        if (!BoardMotor_IsBusy() &&
            (BoardMotor_StartBroadcast(cmds, len, BC_REPLY_LEN) != 0U)) {
            s_phase = BC_SPEED_WAIT;
            s_wait_ms = now_ms;
        }
        break;

    case BC_SPEED_WAIT:
        if (wait_result(now_ms, BC_FUNC_SPEED, TEST_MOTOR_BC_SPEED_OK)) {
            s_phase = BC_SPEED_HOLD;
            s_phase_ms = now_ms;
        }
        break;

    case BC_SPEED_HOLD:
        if ((uint32_t)(now_ms - s_phase_ms) >= BC_MOVE_MS) {
            s_phase = BC_FINAL_STOP_TX;
            s_phase_ms = now_ms;
        }
        break;

    case BC_FINAL_STOP_TX:
        if ((uint32_t)(now_ms - s_phase_ms) < BC_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        len = build_stop(cmds);
        if (!BoardMotor_IsBusy() &&
            (BoardMotor_StartBroadcast(cmds, len, BC_REPLY_LEN) != 0U)) {
            s_phase = BC_FINAL_STOP_WAIT;
            s_wait_ms = now_ms;
        }
        break;

    case BC_FINAL_STOP_WAIT:
        if (wait_result(now_ms, BC_FUNC_STOP, TEST_MOTOR_BC_FINAL_STOP_OK)) {
            s_phase = BC_DISABLE_TX;
            s_phase_ms = now_ms;
        }
        break;

    case BC_DISABLE_TX:
        if ((uint32_t)(now_ms - s_phase_ms) < BC_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        len = build_enable(cmds, 0U);
        if (!BoardMotor_IsBusy() &&
            (BoardMotor_StartBroadcast(cmds, len, BC_REPLY_LEN) != 0U)) {
            s_phase = BC_DISABLE_WAIT;
            s_wait_ms = now_ms;
        }
        break;

    case BC_DISABLE_WAIT:
        if (wait_result(now_ms, BC_FUNC_ENABLE, TEST_MOTOR_BC_DISABLE_OK)) {
            s_phase = BC_DONE;
        }
        break;

    case BC_DONE:
    default:
        break;
    }
}

uint8_t TestMotorBroadcast_Done(void)
{
    return (s_phase == BC_DONE) ? 1U : 0U;
}

uint8_t TestMotorBroadcast_Result(void)
{
    return s_result;
}

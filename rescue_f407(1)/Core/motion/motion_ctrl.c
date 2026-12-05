#include "motion_ctrl.h"
#include "local_odom.h"
#include "board_wheels.h"
#include "enclosure.h"
#include <math.h>
#include <string.h>

#define TRACK_MM 173.94f
#define CONTROL_MS 20U
#define POS_TOL_MM 8.0f
#define YAW_TOL_RAD 0.035f
#define POS_GAIN 2.5f
#define HOLD_YAW_GAIN 2.5f
#define MAX_ACCEL_MM_S2 900.0f
#define MAX_ALPHA_RAD_S2 6.0f
#define RAMP_DT_S ((float)CONTROL_MS * 0.001f)
#define VEL_WATCHDOG_MS 400U
#define MAX_V_MM_S 900.0f
#define MAX_W_RAD_S 4.0f

typedef enum {
    ACT_NONE = 0,
    ACT_DIST,
    ACT_TURN,
    ACT_VEL,
    ACT_CLAW
} ActionKind;

static struct {
    ActionKind kind;
    MotionCtrlResult result;
    float origin_dist;
    float origin_yaw;
    float amount;
    float speed;
    float turn_gain;
    float target_v;
    float target_w;
    float cmd_v;
    float cmd_w;
    uint32_t control_ms;
    uint32_t vel_cmd_ms;
    uint8_t detect_stall;
    uint8_t claw_target;
} act;

static float clampf(float v, float lim)
{
    return fmaxf(-lim, fminf(v, lim));
}

static void wheels_now(float v_mm_s, float w_rad_s)
{
    act.cmd_v = v_mm_s;
    act.cmd_w = w_rad_s;
    BoardWheels_Set(v_mm_s - w_rad_s * TRACK_MM * 0.5f,
                    v_mm_s + w_rad_s * TRACK_MM * 0.5f);
}

static void wheels_ramp(float v_mm_s, float w_rad_s)
{
    act.cmd_v += clampf(v_mm_s - act.cmd_v, MAX_ACCEL_MM_S2 * RAMP_DT_S);
    act.cmd_w += clampf(w_rad_s - act.cmd_w, MAX_ALPHA_RAD_S2 * RAMP_DT_S);
    wheels_now(act.cmd_v, act.cmd_w);
}

void MotionCtrl_Init(void)
{
    memset(&act, 0, sizeof act);
    act.kind = ACT_NONE;
    act.result = MCTRL_IDLE;
    wheels_now(0.0f, 0.0f);
}

void MotionCtrl_Stop(uint32_t now_ms)
{
    act.kind = ACT_NONE;
    act.result = MCTRL_IDLE;
    act.detect_stall = 0U;
    wheels_now(0.0f, 0.0f);
    LocalOdom_ResetStall(now_ms);
}

void MotionCtrl_Distance(float signed_mm, float speed_mm_s,
                         uint8_t detect_stall, uint32_t now_ms)
{
    if (speed_mm_s <= 0.0f) return;
    LocalOdomState o = LocalOdom_Get();
    act.kind = ACT_DIST;
    act.result = MCTRL_RUNNING;
    act.origin_dist = o.dist_mm;
    act.origin_yaw = o.yaw_unwrapped;
    act.amount = signed_mm;
    act.speed = clampf(fabsf(speed_mm_s), MAX_V_MM_S);
    act.detect_stall = detect_stall ? 1U : 0U;
    act.control_ms = now_ms - CONTROL_MS;
    LocalOdom_ResetStall(now_ms);
    BoardWheels_Enable(1U);
}

void MotionCtrl_Turn(float signed_rad, float rate_rad_s, float gain,
                     uint8_t detect_stall, uint32_t now_ms)
{
    if (rate_rad_s == 0.0f) return;
    LocalOdomState o = LocalOdom_Get();
    act.kind = ACT_TURN;
    act.result = MCTRL_RUNNING;
    act.origin_yaw = o.yaw_unwrapped;
    act.amount = signed_rad;
    act.speed = clampf(fabsf(rate_rad_s), MAX_W_RAD_S);
    act.turn_gain = (gain > 0.0f) ? gain : 2.5f;
    act.detect_stall = detect_stall ? 1U : 0U;
    act.control_ms = now_ms - CONTROL_MS;
    LocalOdom_ResetStall(now_ms);
    BoardWheels_Enable(1U);
}

void MotionCtrl_Vel(float v_mm_s, float omega_rad_s,
                    uint8_t detect_stall, uint32_t now_ms)
{
    uint8_t was_vel = (uint8_t)(act.kind == ACT_VEL && act.result == MCTRL_RUNNING);
    act.kind = ACT_VEL;
    act.result = MCTRL_RUNNING;
    act.target_v = clampf(v_mm_s, MAX_V_MM_S);
    act.target_w = clampf(omega_rad_s, MAX_W_RAD_S);
    act.detect_stall = detect_stall ? 1U : 0U;
    act.vel_cmd_ms = now_ms;
    if (!was_vel) {
        act.control_ms = now_ms - CONTROL_MS;
        LocalOdom_ResetStall(now_ms);
    }
    BoardWheels_Enable(1U);
}

uint8_t MotionCtrl_Claw(ClawTarget target, uint32_t now_ms)
{
    uint8_t enc_target = (target == CLAW_OPEN) ? (uint8_t)ENCLOSURE_UP : (uint8_t)ENCLOSURE_DOWN;
    if (!Enclosure_Request(enc_target, now_ms)) return 0U;
    wheels_now(0.0f, 0.0f);
    act.kind = ACT_CLAW;
    act.claw_target = enc_target;
    act.detect_stall = 0U;
    act.result = MCTRL_RUNNING;
    LocalOdom_ResetStall(now_ms);
    return 1U;
}

uint8_t MotionCtrl_ClawIsOpen(void)
{
    return (uint8_t)(Enclosure_GetState() == ENCLOSURE_UP);
}

uint8_t MotionCtrl_ClawIsClosed(void)
{
    return (uint8_t)(Enclosure_GetState() == ENCLOSURE_DOWN);
}

MotionCtrlResult MotionCtrl_GetResult(void) { return act.result; }

void MotionCtrl_Tick(uint32_t now_ms)
{
    if (act.result != MCTRL_RUNNING) return;

    if (act.kind == ACT_CLAW) {
        if ((uint8_t)Enclosure_GetState() == act.claw_target) {
            act.result = MCTRL_DONE;
        }
        return;
    }

    if (BoardWheels_EnableFailed()) {
        wheels_now(0.0f, 0.0f);
        act.result = MCTRL_STALLED;
        return;
    }
    if (!BoardWheels_Enabled()) return;

    if ((uint32_t)(now_ms - act.control_ms) < CONTROL_MS) return;
    act.control_ms = now_ms;

    LocalOdomState o = LocalOdom_Get();
    float v = 0.0f, w = 0.0f;

    if (act.kind == ACT_DIST) {
        float travelled = o.dist_mm - act.origin_dist;
        float err = act.amount - travelled;
        if (fabsf(err) <= POS_TOL_MM) {
            wheels_now(0.0f, 0.0f);
            LocalOdom_ResetStall(now_ms);
            act.result = MCTRL_DONE;
            return;
        }
        v = clampf(err * POS_GAIN, act.speed);
        float yaw_err = act.origin_yaw - o.yaw_unwrapped;
        w = clampf(yaw_err * HOLD_YAW_GAIN, 2.0f);
    } else if (act.kind == ACT_TURN) {
        float turned = o.yaw_unwrapped - act.origin_yaw;
        float err = act.amount - turned;
        if (fabsf(err) <= YAW_TOL_RAD) {
            wheels_now(0.0f, 0.0f);
            LocalOdom_ResetStall(now_ms);
            act.result = MCTRL_DONE;
            return;
        }
        w = clampf(err * act.turn_gain, act.speed);
    } else if (act.kind == ACT_VEL) {
        if ((uint32_t)(now_ms - act.vel_cmd_ms) > VEL_WATCHDOG_MS) {
            v = 0.0f;
            w = 0.0f;
        } else {
            v = act.target_v;
            w = act.target_w;
        }
    }

    if (act.detect_stall) {
        LocalOdom_UpdateStall(v, w, now_ms);
        if (LocalOdom_IsStalled()) {
            wheels_now(0.0f, 0.0f);
            LocalOdom_ResetStall(now_ms);
            act.result = MCTRL_STALLED;
            return;
        }
    } else {
        LocalOdom_ResetStall(now_ms);
    }

    wheels_ramp(v, w);
}

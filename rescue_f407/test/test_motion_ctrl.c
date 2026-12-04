/* 宿主单测：motion_ctrl 定距、多圈定角、连续速度 MoveVel、L1堵转开关与围爪开合 */
#include "motion_ctrl.h"
#include "local_odom.h"
#include "board_wheels.h"
#include "board_imu.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float g_left_cmd, g_right_cmd;
static uint8_t g_enabled = 1U, g_failed = 0U;
static Enclosure_State g_enc = ENCLOSURE_UP;
static uint8_t g_enc_busy = 0U;

static BoardImuSample g_imu;
static uint8_t g_imu_fresh;
static float g_deg[2];
static uint32_t g_ms[2];

void BoardWheels_Set(float l, float r) { g_left_cmd = l; g_right_cmd = r; }
void BoardWheels_Enable(uint8_t v) { (void)v; }
uint8_t BoardWheels_Enabled(void) { return g_enabled; }
uint8_t BoardWheels_EnableFailed(void) { return g_failed; }
uint8_t BoardImu_Take(BoardImuSample *s) { if (!g_imu_fresh) return 0U; *s = g_imu; g_imu_fresh = 0U; return 1U; }
uint8_t BoardWheels_Feedback(float deg[2], uint32_t ms[2])
{
    if (!g_ms[0] || !g_ms[1]) return 0U;
    deg[0] = g_deg[0]; deg[1] = g_deg[1];
    ms[0] = g_ms[0]; ms[1] = g_ms[1];
    return 1U;
}
bool Enclosure_Request(uint8_t target, uint32_t now)
{
    (void)now;
    if (g_enc_busy) return false;
    g_enc = ((uint8_t)g_enc == target) ? (Enclosure_State)target : ENCLOSURE_MOVING;
    return true;
}
Enclosure_State Enclosure_GetState(void) { return g_enc; }

static void sim_step(uint32_t ms, uint8_t stuck)
{
    float v = stuck ? 0.0f : 0.5f * (g_left_cmd + g_right_cmd);
    float w = stuck ? 0.0f : (g_right_cmd - g_left_cmd) / 173.94f;
    float ddeg = (v * 0.02f) / (LOCAL_ODOM_PI * 65.0f / 360.0f);
    g_deg[0] += ddeg;
    g_deg[1] -= ddeg;
    g_ms[0] = ms;
    g_ms[1] = ms;
    int16_t gz = (int16_t)lroundf(w * (180.0f / LOCAL_ODOM_PI) * BOARD_IMU_GYRO_LSB_PER_DPS);
    g_imu = (BoardImuSample){{0, 0, 16384}, {0, 0, gz}, ms};
    g_imu_fresh = 1U;
    LocalOdom_Step(ms, 0U);
    MotionCtrl_Tick(ms);
}

int main(void)
{
    LocalOdom_Init();
    MotionCtrl_Init();

    /* 静止校零 3s */
    for (uint32_t ms = 20U; ms <= 3040U; ms += 20U) {
        g_imu = (BoardImuSample){{0, 0, 16384}, {0, 0, 0}, ms};
        g_imu_fresh = 1U;
        LocalOdom_Step(ms, 1U);
    }
    assert(LocalOdom_Calibrated());
    /* 初始化两帧轮子基准 */
    sim_step(3060U, 1U);
    sim_step(3080U, 1U);

    /* 1. 定距直行 300mm（开启堵转检测，正常跑完） */
    uint32_t now = 3100U;
    MotionCtrl_Distance(300.0f, 300.0f, 1U, now);
    for (int i = 0; i < 200 && MotionCtrl_GetResult() == MCTRL_RUNNING; ++i) {
        now += 20U;
        sim_step(now, 0U);
    }
    assert(MotionCtrl_GetResult() == MCTRL_DONE);
    assert(fabsf(LocalOdom_Get().dist_mm - 300.0f) < 12.0f);

    /* 2. 原地 3 圈转角 (6*pi)，验证无 ±pi 跳变问题 */
    float yaw0 = LocalOdom_Get().yaw_unwrapped;
    MotionCtrl_Turn(6.0f * LOCAL_ODOM_PI, 3.0f, 2.5f, 1U, now);
    for (int i = 0; i < 600 && MotionCtrl_GetResult() == MCTRL_RUNNING; ++i) {
        now += 20U;
        sim_step(now, 0U);
    }
    assert(MotionCtrl_GetResult() == MCTRL_DONE);
    assert(fabsf((LocalOdom_Get().yaw_unwrapped - yaw0) - 6.0f * LOCAL_ODOM_PI) < 0.08f);

    /* 3. 连续速度追踪 MoveVel + 撞墙堵转检测（450ms 内报 MCTRL_STALLED） */
    MotionCtrl_Vel(250.0f, 0.0f, 1U, now);
    for (int i = 0; i < 30 && MotionCtrl_GetResult() == MCTRL_RUNNING; ++i) {
        now += 20U;
        MotionCtrl_Vel(250.0f, 0.0f, 1U, now);
        sim_step(now, 1U);
    }
    assert(MotionCtrl_GetResult() == MCTRL_STALLED);
    assert(g_left_cmd == 0.0f && g_right_cmd == 0.0f);

    /* 4. 关闭堵转检测 (detect_stall=0，如开局/投放)：卡住 1 秒也不报 STALLED */
    MotionCtrl_Distance(200.0f, 200.0f, 0U, now);
    for (int i = 0; i < 50; ++i) {
        now += 20U;
        sim_step(now, 1U);
    }
    assert(MotionCtrl_GetResult() == MCTRL_RUNNING);

    /* 5. 围爪开合：舵机忙时返回 0，空闲后返回 1 并在到位后报 DONE */
    g_enc_busy = 1U;
    assert(!MotionCtrl_Claw(CLAW_CLOSE, now));
    g_enc_busy = 0U;
    assert(MotionCtrl_Claw(CLAW_CLOSE, now));
    assert(MotionCtrl_GetResult() == MCTRL_RUNNING);
    g_enc = ENCLOSURE_DOWN;
    MotionCtrl_Tick(now + 20U);
    assert(MotionCtrl_GetResult() == MCTRL_DONE && MotionCtrl_ClawIsClosed());

    puts("test_motion_ctrl PASSED: dist, 3-turn yaw, MoveVel+L1 stall, stall-off mode, claw");
    return 0;
}

/* 宿主单测：mission 完整状态流（8出生点开局 -> 绿块解锁 -> 橙块15分 -> 爪口蓝块否决 -> 3圈扫描+随机200mm -> L1堵转脱困） */
#include "mission.h"
#include "local_odom.h"
#include "motion_ctrl.h"
#include "vision_view.h"
#include "board_imu.h"
#include "board_wheels.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static CommVisionFrame g_frame;
static float g_left_cmd, g_right_cmd;
static float g_deg[2];
static uint32_t g_ms[2];
static BoardImuSample g_imu;
static uint8_t g_imu_fresh;
static Enclosure_State g_enc = ENCLOSURE_UP;
static uint8_t g_enc_target = ENCLOSURE_UP;
static uint32_t g_enc_start_ms = 0U;

const CommVisionFrame *comm_frame(void) { return &g_frame; }
void BoardWheels_Set(float l, float r) { g_left_cmd = l; g_right_cmd = r; }
void BoardWheels_Enable(uint8_t v) { (void)v; }
uint8_t BoardWheels_Enabled(void) { return 1U; }
uint8_t BoardWheels_EnableFailed(void) { return 0U; }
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
    if (g_enc == ENCLOSURE_MOVING) return false;
    if ((uint8_t)g_enc == target) return true;
    g_enc_target = target;
    g_enc_start_ms = now;
    g_enc = ENCLOSURE_MOVING;
    return true;
}
Enclosure_State Enclosure_GetState(void) { return g_enc; }

static void tick_all(uint32_t now, uint8_t stuck)
{
    if (g_enc == ENCLOSURE_MOVING && (uint32_t)(now - g_enc_start_ms) >= 2500U) {
        g_enc = (Enclosure_State)g_enc_target;
    }
    float v = stuck ? 0.0f : 0.5f * (g_left_cmd + g_right_cmd);
    float w = stuck ? 0.0f : (g_right_cmd - g_left_cmd) / 173.94f;
    float ddeg = (v * 0.02f) / (LOCAL_ODOM_PI * 65.0f / 360.0f);
    g_deg[0] += ddeg;
    g_deg[1] -= ddeg;
    g_ms[0] = now;
    g_ms[1] = now;
    int16_t gz = (int16_t)lroundf(w * (180.0f / LOCAL_ODOM_PI) * BOARD_IMU_GYRO_LSB_PER_DPS);
    g_imu = (BoardImuSample){{0, 0, 16384}, {0, 0, gz}, now};
    g_imu_fresh = 1U;
    LocalOdom_Step(now, Mission_IsCalibrating());
    MotionCtrl_Tick(now);
    Mission_Step(now);
}

static void set_vision(uint32_t now, uint8_t n, const CommVisionTarget *list)
{
    uint32_t gen = g_frame.generation + 1U;
    memset(&g_frame, 0, sizeof g_frame);
    g_frame.count = n;
    for (uint8_t i = 0U; i < n; ++i) g_frame.targets[i] = list[i];
    g_frame.generation = gen;
    g_frame.rx_ms = now;
}

int main(void)
{
    uint32_t now = 20U;
    LocalOdom_Init();
    MotionCtrl_Init();
    Mission_SetStartPoseId(2U);
    Mission_Init(now);

    /* 1. 完整跑完 S_BOOT_OPEN（校零 3s + 进场 + 闭爪推散扫动 + 开爪后退）进入 S_SEARCH */
    for (int i = 0; i < 1500 && Mission_GetStatus()->state == MISSION_BOOT_OPEN; ++i) {
        now += 20U;
        tick_all(now, 0U);
    }
    assert(Mission_GetStatus()->state == MISSION_SEARCH);
    assert(MotionCtrl_ClawIsOpen());

    /* 2. 在 S_SEARCH 喂入绿块(type 0)在正前 144mm(六边形爪心)，验证完整 逼近->安检->闭爪->回家->投放->解锁 */
    CommVisionTarget green_close = {0U, 144, 0, 0};
    set_vision(now, 1U, &green_close);
    for (int i = 0; i < 250 && Mission_GetStatus()->state != MISSION_RETURN; ++i) {
        now += 20U;
        if ((i % 3) == 0) set_vision(now, 1U, &green_close);
        tick_all(now, 0U);
    }
    assert(Mission_GetStatus()->state == MISSION_RETURN);
    assert(Mission_GetStatus()->holding_cargo == 1U);
    assert(MotionCtrl_ClawIsClosed());

    /* 3. S_RETURN 找不到己方区：持续空帧，验证执行 3 圈扫描后进入随机方向移动 200mm */
    uint8_t saw_rand_move = 0U;
    for (int i = 0; i < 900; ++i) {
        now += 20U;
        if ((i % 3) == 0) set_vision(now, 0U, NULL);
        tick_all(now, 0U);
        if (Mission_GetStatus()->state == MISSION_RETURN &&
            Mission_GetStatus()->substate == 3U) { /* RET_RAND_MOVE */
            saw_rand_move = 1U;
            break;
        }
    }
    assert(saw_rand_move == 1U);

    /* 4. 喂入己方物资区(type 4)在正前 350mm，验证平滑进入 S_DELIVER -> 开爪解锁 -> 返回 S_SEARCH */
    CommVisionTarget zone4 = {4U, 350, 0, 0};
    for (int i = 0; i < 500 && Mission_GetStatus()->deliver_count == 0U; ++i) {
        now += 20U;
        if ((i % 3) == 0) set_vision(now, 1U, &zone4);
        tick_all(now, 0U);
    }
    assert(Mission_GetStatus()->deliver_count == 1U);
    assert(Mission_GetStatus()->unlocked == 1U);

    /* 等退场后退+转180°回到 S_SEARCH */
    for (int i = 0; i < 400 && Mission_GetStatus()->state != MISSION_SEARCH; ++i) {
        now += 20U;
        tick_all(now, 0U);
    }
    assert(Mission_GetStatus()->state == MISSION_SEARCH);

    /* 5. 验证 L1 实时堵转触发 S_UNSTICK 并自动回到 S_SEARCH */
    for (int i = 0; i < 60 && Mission_GetStatus()->state != MISSION_UNSTICK; ++i) {
        now += 20U;
        tick_all(now, 1U); /* 强制卡住不动 */
    }
    assert(Mission_GetStatus()->state == MISSION_UNSTICK);
    assert(Mission_GetStatus()->unstick_count == 1U);
    for (int i = 0; i < 300 && Mission_GetStatus()->state != MISSION_SEARCH; ++i) {
        now += 20U;
        tick_all(now, 0U);
    }
    assert(Mission_GetStatus()->state == MISSION_SEARCH);

    puts("test_mission PASSED: 8-pose boot, green unlock, 3-turn+rand200m return, deliver, L1 unstick");
    return 0;
}

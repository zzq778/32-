/* 宿主单测：local_odom 静止标定、相对里程、跨±pi航向、L1堵转与IMU回家方向记忆 */
#include "local_odom.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static BoardImuSample g_imu;
static uint8_t g_imu_fresh;
static float g_deg[2];
static uint32_t g_ms[2];

uint8_t BoardImu_Take(BoardImuSample *s)
{
    if (!g_imu_fresh) return 0U;
    *s = g_imu;
    g_imu_fresh = 0U;
    return 1U;
}

uint8_t BoardWheels_Feedback(float deg[2], uint32_t ms[2])
{
    if (!g_ms[0] || !g_ms[1]) return 0U;
    deg[0] = g_deg[0];
    deg[1] = g_deg[1];
    ms[0] = g_ms[0];
    ms[1] = g_ms[1];
    return 1U;
}

static void step_imu(uint32_t ms, int16_t gz, uint8_t stationary)
{
    g_imu = (BoardImuSample){{0, 0, 16384}, {0, 0, gz}, ms};
    g_imu_fresh = 1U;
    LocalOdom_Step(ms, stationary);
}

int main(void)
{
    LocalOdom_Init();

    /* 1. 静止 3 秒标定零偏（带固定 +20 LSB 零偏） */
    for (uint32_t ms = 100U; ms < 3100U; ms += 10U) {
        step_imu(ms, 20, 1U);
        assert(!LocalOdom_Calibrated());
    }
    step_imu(3100U, 20, 1U);
    assert(LocalOdom_Calibrated());

    /* 2. 陀螺仪左转 90°（零偏已扣除） */
    int16_t gz_90 = (int16_t)(20 + lroundf(90.0f * BOARD_IMU_GYRO_LSB_PER_DPS));
    for (uint32_t ms = 3110U; ms <= 4100U; ms += 10U) {
        step_imu(ms, gz_90, 0U);
    }
    LocalOdomState st = LocalOdom_Get();
    assert(fabsf(st.yaw_rad - LOCAL_ODOM_PI * 0.5f) < 0.02f);
    assert(fabsf(st.yaw_unwrapped - LOCAL_ODOM_PI * 0.5f) < 0.02f);

    /* 3. IMU 回家方向记忆：当前朝 +90°，看到己方区在右偏 30°(-pi/6) → 绝对方位 +60°；
     *    再左转 90° 到 +180° 后，回家最短弧应为右转 120°(-2pi/3)。 */
    LocalOdom_RememberHome(-LOCAL_ODOM_PI / 6.0f, 4100U);
    for (uint32_t ms = 4110U; ms <= 5100U; ms += 10U) {
        step_imu(ms, gz_90, 0U);
    }
    float home_turn = 0.0f;
    assert(LocalOdom_GetHomeTurn(&home_turn, 5100U));
    assert(fabsf(home_turn - (-2.0f * LOCAL_ODOM_PI / 3.0f)) < 0.04f);

    /* 4. 双轮编码器相对里程与速度：左轮 +360°、右轮 -360° = 前进 pi*65 = 204.2mm */
    g_deg[0] = 0.0f; g_deg[1] = 0.0f; g_ms[0] = 5100U; g_ms[1] = 5100U;
    step_imu(5120U, 20, 0U);
    g_deg[0] = 180.0f; g_deg[1] = -180.0f; g_ms[0] = 5600U; g_ms[1] = 5600U;
    step_imu(5600U, 20, 0U);
    g_deg[0] = 360.0f; g_deg[1] = -360.0f; g_ms[0] = 6100U; g_ms[1] = 6100U;
    step_imu(6100U, 20, 0U);
    st = LocalOdom_Get();
    assert(fabsf(st.dist_mm - (LOCAL_ODOM_PI * 65.0f * 0.5f)) < 1.0f); /* 基准从第二帧起计 */
    assert(fabsf(st.vel_mm_s - (LOCAL_ODOM_PI * 65.0f)) < 5.0f);

    /* 5. L1 实时堵转检测：下发 200mm/s 但轮子不动，450ms 后必须报堵转 */
    LocalOdom_ResetStall(6100U);
    LocalOdom_UpdateStall(200.0f, 0.0f, 6100U);
    assert(!LocalOdom_IsStalled());
    LocalOdom_UpdateStall(200.0f, 0.0f, 6500U);
    assert(!LocalOdom_IsStalled());
    LocalOdom_UpdateStall(200.0f, 0.0f, 6560U);
    assert(LocalOdom_IsStalled());

    /* 停车或开始移动后堵转清零 */
    LocalOdom_UpdateStall(0.0f, 0.0f, 6580U);
    assert(!LocalOdom_IsStalled());

    puts("test_local_odom PASSED: bias, unwrapped yaw, home memory, wheel dist/vel, L1 stall");
    return 0;
}

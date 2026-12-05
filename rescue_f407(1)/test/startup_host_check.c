/* 开局联测：校零、朝中心、驶入推散起始位置。 */
#include "startup.h"
#include "field_config.h"
#include "motion.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static Pose pos, init_pos;
static MotionResult result = MOTION_IDLE;
static uint8_t calibrated, command;
static float last_speed, last_x, last_y, init_zone_y;

void Pose_Init(Pose p, const Pose z[2])
{
    const float zone_y = (Field_GetOwnSide() == FIELD_SIDE_UPPER) ? 1350.0f : -1350.0f;
    pos = init_pos = p;
    init_zone_y = z[0].y_mm;
    assert(fabsf(z[0].y_mm - zone_y) < 1);
}
Pose Pose_Get(void) { return pos; }
uint8_t Pose_Calibrated(void) { return calibrated; }
Enclosure_State Enclosure_GetState(void) { return ENCLOSURE_UP; }
MotionResult Motion_GetResult(void) { return result; }
void Motion_Point(float x, float y, float s, uint32_t ms)
{
    (void)ms;
    command = 2; last_x = x; last_y = y; last_speed = s;
    result = MOTION_RUNNING;
}
void Motion_Turn(float r, float s, uint32_t ms)
{
    (void)r; (void)s; (void)ms;
    command = 3; result = MOTION_RUNNING;
}
void Motion_Distance(float d, float s, uint32_t ms)
{
    (void)d; (void)s; (void)ms;
    command = 4; result = MOTION_RUNNING;
}

static void run_to_spread_start(void)
{
    Startup_Init(0);
    Startup_Step(1000);
    assert(Startup_Stationary() && !Startup_Bumps() && !command);
    calibrated = 1;
    Startup_Step(3000);
    Startup_Step(3020);
    assert(command == 3);
    result = MOTION_DONE;
    Startup_Step(7020);
    Startup_Step(7040);
    assert(command == 2 && last_speed == 350.0f);
    assert(fabsf(last_x + 424.26407f) < 0.01f);
    assert(fabsf(last_y - 424.26407f) < 0.01f);
}

static void reset_run(void)
{
    calibrated = 0;
    result = MOTION_IDLE;
    command = 0;
}

int main(void)
{
    Startup_Init(0);
    assert(fabsf(init_pos.x_mm + 1301.5f) < 1);

    /* 运行时选点：6 号在下侧；非法值被拒绝，直接写坏全局时回退默认 2。 */
    Startup_SetPoseId(6U);
    assert(Startup_GetPoseId() == 6U);
    Startup_Init(0);
    assert(fabsf(init_pos.x_mm + 1301.5f) < 1);
    assert(fabsf(init_pos.y_mm + 1270.3f) < 1);
    assert(fabsf(init_pos.theta_rad - FIELD_PI * 0.5f) < 0.001f);
    Startup_SetPoseId(0U);
    assert(Startup_GetPoseId() == 6U);
    Startup_SetPoseId(START_POSE_COUNT + 1U);
    assert(Startup_GetPoseId() == 6U);
    g_start_pose_id = 0U;
    Startup_Init(0);
    assert(Startup_GetPoseId() == START_POSE_ID);
    assert(fabsf(init_pos.x_mm + 1301.5f) < 1);
    assert(fabsf(init_pos.y_mm - 1270.3f) < 1);
    assert(fabsf(init_pos.theta_rad + FIELD_PI * 0.5f) < 0.001f);

    /* 放置区颜色运行时可改：红=上侧，蓝=下侧；非法值被拒绝。 */
    Field_SetOwnSide(FIELD_SIDE_RED);
    assert(Field_GetOwnSide() == FIELD_SIDE_RED);
    Startup_Init(0);
    assert(init_zone_y > 0.0f);
    Field_SetOwnSide(FIELD_SIDE_BLUE);
    assert(Field_GetOwnSide() == FIELD_SIDE_BLUE);
    Startup_Init(0);
    assert(init_zone_y < 0.0f);
    Field_SetOwnSide(2U);
    assert(Field_GetOwnSide() == FIELD_SIDE_BLUE);

    /* 正常路径：没有视觉等待，也没有固定推散。 */
    run_to_spread_start();
    result = MOTION_DONE;
    Startup_Step(8000);
    assert(Startup_Done());
    assert(!Startup_Blocked());
    assert(command == 2);
    assert(!Startup_Bumps());

    /* 进场受阻后立即置位 Startup_Blocked，交由决策跳过推散直接搜索。 */
    reset_run();
    run_to_spread_start();
    command = 0;
    result = MOTION_BLOCKED;
    Startup_Step(9000);
    assert(!Startup_Done());
    assert(Startup_Blocked());
    assert(command == 0);

    /* 朝中心受阻也不终止：继续进场，由到点环继续校正航向。 */
    reset_run();
    Startup_Init(0);
    Startup_Step(1);
    calibrated = 1;
    Startup_Step(3000);
    Startup_Step(3020);
    assert(command == 3);
    result = MOTION_BLOCKED;
    Startup_Step(4000);
    Startup_Step(4020);
    assert(!Startup_Done());
    assert(command == 2);

    puts("startup passed: calibrate, face center, spread approach, blocked approach");
    return 0;
}

#include "startup.h"
#include "field_config.h"
#include "motion.h"
#include "enclosure.h"
#include <math.h>

/* 校零后朝向场地中心，驶入同侧的推散起始位置。 */
#define FACE_RATE_RAD_S 1.2f
#define SPREAD_APPROACH_SPEED_MM_S 350.0f
#define SPREAD_START_DIAGONAL_MM 424.26407f

/* 摆放位置沿用旧基线：车体边沿距场界100mm。 */
static const Pose starts[START_POSE_COUNT] = {
    {-1270.3f,1301.5f,0}, {-1301.5f,1270.3f,-FIELD_PI/2},
    {1270.3f,1301.5f,FIELD_PI}, {1301.5f,1270.3f,-FIELD_PI/2},
    {-1270.3f,-1301.5f,0}, {-1301.5f,-1270.3f,FIELD_PI/2},
    {1270.3f,-1301.5f,FIELD_PI}, {1301.5f,-1270.3f,FIELD_PI/2}
};
_Static_assert(START_POSE_ID >= 1 && START_POSE_ID <= START_POSE_COUNT,
               "START_POSE_ID must be 1..8");

/* 现场只改这一行：1..8。必须在 Startup_Init 之前生效。 */
uint8_t g_start_pose_id = START_POSE_ID;

void Startup_SetPoseId(uint8_t pose_id)
{
    if (pose_id >= 1U && pose_id <= START_POSE_COUNT) {
        g_start_pose_id = pose_id;
    }
}

uint8_t Startup_GetPoseId(void)
{
    return g_start_pose_id;
}

typedef enum {
    CALIBRATE,
    FACE_CENTER,
    APPROACH_SPREAD_START,
    DONE,
    BLOCKED
} Stage;

static Stage stage;
static uint8_t entered;

static void change(Stage next, uint32_t now)
{
    (void)now;
    stage = next;
    entered = 1;
}

void Startup_Init(uint32_t now)
{
    uint8_t pose_id = g_start_pose_id;
    uint8_t own_side = g_field_own_side;

    if (pose_id < 1U || pose_id > START_POSE_COUNT) {
        pose_id = START_POSE_ID;
        g_start_pose_id = pose_id;
    }
    if (own_side != FIELD_SIDE_UPPER && own_side != FIELD_SIDE_LOWER) {
        own_side = FIELD_OWN_SIDE;
    }
    /* 场地几何是单一配置源：开局、Pose、World 都从这里取己方区域。 */
    Field_Init(own_side);
    Pose zones[2];
    Field_GetOwnZonePoses(zones);
    Pose_Init(starts[pose_id - 1U], zones);
    change(CALIBRATE, now);
}

uint8_t Startup_Done(void) { return (uint8_t)(stage == DONE); }
uint8_t Startup_Blocked(void) { return (uint8_t)(stage == BLOCKED); }

uint8_t Startup_Stationary(void)
{
    return (uint8_t)(stage == CALIBRATE && Enclosure_GetState() == ENCLOSURE_UP);
}
uint8_t Startup_Bumps(void)
{
    /* 开局路径不跨减速带；保留入参给 Pose，始终为 0。 */
    return 0;
}

void Startup_Step(uint32_t now)
{
    Pose p = Pose_Get();
    MotionResult result = Motion_GetResult();

    switch (stage) {
    case CALIBRATE:
        /* 围挡升起且静止满3秒，IMU零偏才可信；等待不阻塞串口。 */
        if (Enclosure_GetState() == ENCLOSURE_UP && Pose_Calibrated()) {
            change(FACE_CENTER, now);
        }
        break;

    case FACE_CENTER:
        if (entered) {
            entered = 0;
            float heading = remainderf(atan2f(-p.y_mm, -p.x_mm) - p.theta_rad,
                                       2.0f * FIELD_PI);
            Motion_Turn(heading, FACE_RATE_RAD_S, now);
        } else if (result == MOTION_DONE || result == MOTION_BLOCKED) {
            change(APPROACH_SPREAD_START, now);
        }
        break;

    case APPROACH_SPREAD_START:
        if (entered) {
            entered = 0;
            /* 沿用原先距中心 600 mm 的对角线进场位置。 */
            Motion_Point(copysignf(SPREAD_START_DIAGONAL_MM, p.x_mm),
                         copysignf(SPREAD_START_DIAGONAL_MM, p.y_mm),
                         SPREAD_APPROACH_SPEED_MM_S, now);
        } else if (result == MOTION_DONE) {
            change(DONE, now);
        } else if (result == MOTION_BLOCKED) {
            /* 进场受阻立即标记，由决策机跳过开局推散直接接管搜索，不空等 30 s 超时。 */
            change(BLOCKED, now);
        }
        break;

    case BLOCKED:
    case DONE:
    default:
        /* 开局结束；不再下发动作，等待决策接管。 */
        break;
    }
}

#include "motion.h"
#include "board_wheels.h"
#include "enclosure.h"
#include <math.h>

#define PI 3.14159265358979323846f
#define TRACK_MM 173.94f /* 两轮中心距；差速公式用它把角速度换成轮速差。 */
#define CONTROL_MS 20U /* 每20ms更新一次目标轮速，主循环本身不等待。 */
#define POSITION_TOL_MM 7.0f
#define HEADING_TOL_RAD 0.03f
#define HEADING_GAIN 2.0f
#define POSITION_GAIN 2.0f
#define TURN_FIRST_RAD 0.35f
/* 软件限加速度：20ms 内最多改变这么多，避免速度阶跃。
 * 停在目标/受阻时仍立即零速，保证停车距离和已有容差不变。 */
#define MAX_ACCEL_MM_S2 400.0f
#define MAX_ALPHA_RAD_S2 4.0f
#define RAMP_DT_S ((float)CONTROL_MS * 0.001f)

static struct {
    /* 一个时刻只执行一个动作；新命令直接覆盖旧动作。 */
    enum { NONE, DISTANCE, TURN, POINT, ENCLOSURE, TIMED } kind;
    MotionResult result;
    Pose origin, goal; /* 起点用于定距/转角；goal仅用于到点。 */
    float amount, speed, turn_progress, last_heading, turn_gain;
    uint32_t budget_ms;
    /* deadline用于超时退出；control_ms用于20ms轮速更新节拍。 */
    uint32_t deadline_ms, control_ms;
    uint8_t enclosure_target;
} action;

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(value, limit));
}

/* 当前已下发的车体速度，用于20ms斜坡。 */
static float commanded_v, commanded_omega;

static void wheels_now(float forward_mm_s, float omega_rad_s)
{
    /* 差速车轮距173.94mm；符号由 board_wheels 映射到两轮电机。 */
    commanded_v = forward_mm_s;
    commanded_omega = omega_rad_s;
    BoardWheels_Set(forward_mm_s - omega_rad_s * TRACK_MM * 0.5f,
                    forward_mm_s + omega_rad_s * TRACK_MM * 0.5f);
}

static void wheels_ramp(float forward_mm_s, float omega_rad_s)
{
    /* 只限制变化率；目标本身仍由位置/航向闭环给出。 */
    commanded_v += clamp(forward_mm_s - commanded_v, MAX_ACCEL_MM_S2 * RAMP_DT_S);
    commanded_omega += clamp(omega_rad_s - commanded_omega,
                             MAX_ALPHA_RAD_S2 * RAMP_DT_S);
    wheels_now(commanded_v, commanded_omega);
}

void Motion_Init(void)
{
    /* 初始化不使能电机；只有收到动作命令后才请求使能。 */
    action.kind = NONE;
    action.result = MOTION_IDLE;
    action.control_ms = 0;
    wheels_now(0, 0);
}

void Motion_Stop(void)
{
    /* 取消本次动作并下发零轮速；舵机若已发出升降命令，仍会完成动作。 */
    action.kind = NONE;
    action.result = MOTION_IDLE;
    wheels_now(0, 0);
}

static void start(float span, float speed, uint32_t now_ms)
{
    /* 距离和速度只用于估计允许时长；不在这里等待动作结束。 */
    action.result = MOTION_RUNNING;
    action.speed = fabsf(speed);
    action.control_ms = now_ms - CONTROL_MS;
    /* 允许减速和转向，但动作迟迟未完成时向决策报告受阻，不能无限顶住。 */
    action.budget_ms = (uint32_t)(fabsf(span) / action.speed * 3000.0f) + 1000U;
    action.deadline_ms = 0;
    BoardWheels_Enable(1);
}

void Motion_Distance(float signed_mm, float speed_mm_s, uint32_t now_ms)
{
    if (speed_mm_s <= 0) return;
    /* 记住车体起点与朝向；负距离表示沿起始车头方向后退。 */
    action.kind = DISTANCE;
    action.origin = Pose_Get();
    action.amount = signed_mm;
    start(signed_mm, speed_mm_s, now_ms);
}

void Motion_Timed(float speed_mm_s, uint32_t duration_ms)
{
    /* 过减速带时里程暂不可信：按时间给轮速，不读取定位位移。 */
    action.kind = TIMED;
    action.amount = speed_mm_s;
    action.budget_ms = duration_ms;
    action.deadline_ms = 0; /* 使能确认后才开始计时。 */
    action.result = MOTION_RUNNING;
    action.control_ms = 0;
    BoardWheels_Enable(1);
}

void Motion_Turn(float signed_rad, float rate_rad_s, uint32_t now_ms)
{
    Motion_TurnTuned(signed_rad, rate_rad_s, HEADING_GAIN, 0U, now_ms);
}

void Motion_TurnTuned(float signed_rad, float rate_rad_s, float heading_gain,
                      uint32_t min_budget_ms, uint32_t now_ms)
{
    if (rate_rad_s == 0) return;
    /* 转角的正负决定方向，转速只取大小；旧配置的负扫描速度也可直接传入。 */
    action.kind = TURN;
    action.origin = Pose_Get();
    action.amount = signed_rad;
    action.turn_progress = 0;
    action.last_heading = action.origin.theta_rad;
    action.turn_gain = heading_gain;
    start(signed_rad * TRACK_MM * 0.5f, fabsf(rate_rad_s) * TRACK_MM * 0.5f, now_ms);
    if (action.budget_ms < min_budget_ms)
        action.budget_ms = min_budget_ms;
}

void Motion_Point(float x_mm, float y_mm, float speed_mm_s, uint32_t now_ms)
{
    if (speed_mm_s <= 0) return;
    /* 本层只追目标坐标；沿途是否可走由决策/规划决定。 */
    action.kind = POINT;
    action.goal = (Pose){x_mm, y_mm, 0};
    Pose p = Pose_Get();
    start(hypotf(x_mm - p.x_mm, y_mm - p.y_mm) + TRACK_MM,
          speed_mm_s, now_ms);
}

uint8_t Motion_Enclosure(uint8_t target, uint32_t now_ms)
{
    /* 围挡PWM由舵机驱动写入；运动状态机只等2.5秒计时状态。 */
    if (!Enclosure_Request(target, now_ms)) return 0;
    wheels_now(0, 0);
    action.kind = ENCLOSURE;
    action.enclosure_target = target;
    action.result = MOTION_RUNNING;
    return 1;
}

MotionResult Motion_GetResult(void) { return action.result; }

void Motion_Tick(uint32_t now_ms)
{
    /* 周期入口只推进一步；完成/受阻后保留结果，供决策读取。 */
    if (action.result != MOTION_RUNNING) return;
    if (action.kind != ENCLOSURE) {
        if (BoardWheels_EnableFailed()) {
            wheels_now(0, 0);
            action.result = MOTION_BLOCKED;
            return;
        }
        if (!BoardWheels_Enabled()) return;
        if (!action.deadline_ms) action.deadline_ms = now_ms + action.budget_ms;
    }
    if (action.kind == TIMED) {
        /* 定时直行与位姿估计无关；按20ms斜坡给速，到时零速并报告完成。 */
        if (now_ms - action.control_ms >= CONTROL_MS) {
            action.control_ms = now_ms;
            wheels_ramp(action.amount, 0);
        }
        if ((int32_t)(now_ms - action.deadline_ms) >= 0) {
            wheels_now(0, 0);
            action.result = MOTION_DONE;
        }
        return;
    }
    if (action.kind == ENCLOSURE) {
        /* 舵机无反馈：驱动计时结束即视为动作完成。 */
        if ((uint8_t)Enclosure_GetState() == action.enclosure_target)
            action.result = MOTION_DONE;
        return;
    }
    if (now_ms - action.control_ms < CONTROL_MS) return;
    action.control_ms = now_ms;
    Pose p = Pose_Get();
    float v = 0, omega = 0, error;
    if (action.kind == DISTANCE) {
        /* 将当前位置减去起点，再投影到起始车头方向得到有符号路程。 */
        float c = cosf(action.origin.theta_rad), s = sinf(action.origin.theta_rad);
        float travelled = (p.x_mm - action.origin.x_mm) * c +
                          (p.y_mm - action.origin.y_mm) * s;
        error = action.amount - travelled;
        if (fabsf(error) <= POSITION_TOL_MM) goto done;
        v = clamp(error * POSITION_GAIN, action.speed);
        omega = clamp(remainderf(action.origin.theta_rad - p.theta_rad, 2.0f * PI) *
                      HEADING_GAIN, 2.0f);
    } else if (action.kind == TURN) {
        /* 航向自身会在±π折返；累计相邻两次差值才能完成整圈扫描。 */
        action.turn_progress += remainderf(p.theta_rad - action.last_heading, 2.0f * PI);
        action.last_heading = p.theta_rad;
        error = action.amount - action.turn_progress;
        if (fabsf(error) <= HEADING_TOL_RAD) goto done;
        omega = clamp(error * action.turn_gain, action.speed * 2.0f / TRACK_MM);
    } else {
        /* 先朝目标转向；角差小于0.35rad后才同时向前走。 */
        float dx = action.goal.x_mm - p.x_mm, dy = action.goal.y_mm - p.y_mm;
        error = hypotf(dx, dy);
        if (error <= POSITION_TOL_MM) goto done;
        float heading = remainderf(atan2f(dy, dx) - p.theta_rad, 2.0f * PI);
        omega = clamp(heading * HEADING_GAIN, 2.0f);
        if (fabsf(heading) < TURN_FIRST_RAD) v = clamp(error * POSITION_GAIN, action.speed);
    }
    if ((int32_t)(now_ms - action.deadline_ms) >= 0) {
        /* 超时向决策报告受阻，避免一直顶着障碍物。 */
        wheels_now(0, 0);
        action.result = MOTION_BLOCKED;
        return;
    }
    wheels_ramp(v, omega);
    return;
done:
    wheels_now(0, 0);
    action.result = MOTION_DONE;
}

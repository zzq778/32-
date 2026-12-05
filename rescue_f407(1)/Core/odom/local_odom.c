#include "local_odom.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <math.h>
#include <string.h>

#define WHEEL_MM_PER_DEG (LOCAL_ODOM_PI * 65.0f / 360.0f)
#define GYRO_RAD_PER_LSB ((LOCAL_ODOM_PI / 180.0f) / BOARD_IMU_GYRO_LSB_PER_DPS)
#define BIAS_MS 3000U
#define GRAVITY_GAIN 0.02f

/* 堵转判定阈值：给指令后 450ms 内位移 < 10mm 且转角 < 0.05rad 判堵转。 */
#define STALL_CMD_V_MM_S 40.0f
#define STALL_CMD_W_RAD_S 0.30f
#define STALL_PROGRESS_MM 10.0f
#define STALL_PROGRESS_RAD 0.05f

typedef struct {
    float degree;
    uint32_t ms;
} WheelPoint;

static LocalOdomState st;
static WheelPoint wheel[2][2];
static float gyro_bias[3], bias_sum[3], paired_deg[2];
static float roll_rad, pitch_rad;
static uint32_t bias_start, bias_count, last_imu_ms, paired_ms;

/* 堵转滑动锚点 */
static float stall_anchor_dist;
static float stall_anchor_yaw;
static uint32_t stall_anchor_ms;
static uint8_t stall_tracking;

/* IMU 回家方向记忆 */
static float home_yaw_rad;
static uint32_t home_seen_ms;

float LocalOdom_WrapAngle(float rad)
{
    return remainderf(rad, 2.0f * LOCAL_ODOM_PI);
}

void LocalOdom_Init(void)
{
    memset(&st, 0, sizeof st);
    memset(wheel, 0, sizeof wheel);
    memset(gyro_bias, 0, sizeof gyro_bias);
    memset(bias_sum, 0, sizeof bias_sum);
    paired_deg[0] = paired_deg[1] = 0.0f;
    roll_rad = pitch_rad = 0.0f;
    bias_start = bias_count = last_imu_ms = paired_ms = 0U;
    stall_anchor_dist = 0.0f;
    stall_anchor_yaw = 0.0f;
    stall_anchor_ms = 0U;
    stall_tracking = 0U;
    home_yaw_rad = 0.0f;
    home_seen_ms = 0U;
}

static void accept_imu(uint8_t stationary)
{
    BoardImuSample s;
    if (!BoardImu_Take(&s)) return;

    if (!st.calibrated) {
        if (!stationary) {
            bias_start = bias_count = 0U;
            memset(bias_sum, 0, sizeof bias_sum);
            return;
        }
        if (bias_count == 0U) bias_start = s.ms;
        for (unsigned i = 0U; i < 3U; ++i) bias_sum[i] += (float)s.gyro[i];
        ++bias_count;
        if ((uint32_t)(s.ms - bias_start) >= BIAS_MS) {
            for (unsigned i = 0U; i < 3U; ++i) {
                gyro_bias[i] = bias_sum[i] / (float)bias_count;
            }
            st.calibrated = 1U;
            last_imu_ms = s.ms;
        }
        return;
    }

    uint32_t dt = s.ms - last_imu_ms;
    last_imu_ms = s.ms;
    if (dt > 0U && dt < 100U) {
        /* 传感器 [Y, -X, Z] 对应车体 [前, 左, 上] */
        float p = ((float)s.gyro[1] - gyro_bias[1]) * GYRO_RAD_PER_LSB;
        float q = -((float)s.gyro[0] - gyro_bias[0]) * GYRO_RAD_PER_LSB;
        float r = ((float)s.gyro[2] - gyro_bias[2]) * GYRO_RAD_PER_LSB;
        float sec = (float)dt * 0.001f;
        float sn = sinf(roll_rad), cs = cosf(roll_rad);
        float horizontal = q * sn + r * cs;
        float cp = cosf(pitch_rad);
        if (fabsf(cp) > 0.2f) {
            float yaw_rate = horizontal / cp;
            st.omega_rad_s = yaw_rate;
            st.yaw_unwrapped += yaw_rate * sec;
            st.yaw_rad = LocalOdom_WrapAngle(st.yaw_unwrapped);
            roll_rad += (p + tanf(pitch_rad) * horizontal) * sec;
        }
        pitch_rad += (q * cs - r * sn) * sec;
    }

    /* 模长接近 1g 时用重力慢修正横滚/俯仰，防止长赛程倾角飘移 */
    float ax = (float)s.accel[1], ay = -(float)s.accel[0], az = (float)s.accel[2];
    float norm2 = ax * ax + ay * ay + az * az;
    float g2 = BOARD_IMU_ACCEL_LSB_PER_G * BOARD_IMU_ACCEL_LSB_PER_G;
    if (norm2 > 0.64f * g2 && norm2 < 1.44f * g2) {
        float roll_g = atan2f(ay, az);
        float pitch_g = atan2f(-ax, sqrtf(ay * ay + az * az));
        roll_rad += GRAVITY_GAIN * LocalOdom_WrapAngle(roll_g - roll_rad);
        pitch_rad += GRAVITY_GAIN * (pitch_g - pitch_rad);
    }
}

static void read_wheels(void)
{
    float deg[2];
    uint32_t ms[2];
    if (!BoardWheels_Feedback(deg, ms)) return;
    for (unsigned i = 0U; i < 2U; ++i) {
        if (ms[i] != wheel[i][1].ms) {
            wheel[i][0] = wheel[i][1];
            wheel[i][1] = (WheelPoint){deg[i], ms[i]};
        }
    }
}

static uint8_t wheel_at(unsigned i, uint32_t at, float *degree)
{
    WheelPoint a = wheel[i][0], b = wheel[i][1];
    if (!a.ms || !b.ms || (int32_t)(at - a.ms) < 0 ||
        (int32_t)(at - b.ms) > 0 || b.ms == a.ms) {
        return 0U;
    }
    *degree = a.degree + (b.degree - a.degree) *
              (float)(at - a.ms) / (float)(b.ms - a.ms);
    return 1U;
}

static void accept_wheels(void)
{
    read_wheels();
    uint32_t at = (int32_t)(wheel[0][1].ms - wheel[1][1].ms) < 0
                  ? wheel[0][1].ms : wheel[1][1].ms;
    float matched[2];
    if (!at || !wheel_at(0U, at, &matched[0]) || !wheel_at(1U, at, &matched[1])) {
        return;
    }
    if (!paired_ms) {
        paired_deg[0] = matched[0];
        paired_deg[1] = matched[1];
        paired_ms = at;
        return;
    }
    int32_t dt_ms = (int32_t)(at - paired_ms);
    if (dt_ms <= 0) return;

    float left_mm = (matched[0] - paired_deg[0]) * WHEEL_MM_PER_DEG;
    float right_mm = -(matched[1] - paired_deg[1]) * WHEEL_MM_PER_DEG;
    float ds_mm = 0.5f * (left_mm + right_mm);
    st.dist_mm += ds_mm;
    if (dt_ms <= 1000) {
        st.vel_mm_s = ds_mm * (1000.0f / (float)dt_ms);
    }
    paired_deg[0] = matched[0];
    paired_deg[1] = matched[1];
    paired_ms = at;
}

void LocalOdom_Step(uint32_t now_ms, uint8_t stationary)
{
    (void)now_ms;
    accept_imu(stationary);
    if (!st.calibrated) return;
    accept_wheels();
}

LocalOdomState LocalOdom_Get(void) { return st; }
uint8_t LocalOdom_Calibrated(void) { return st.calibrated; }

void LocalOdom_ResetStall(uint32_t now_ms)
{
    stall_anchor_dist = st.dist_mm;
    stall_anchor_yaw = st.yaw_unwrapped;
    stall_anchor_ms = now_ms;
    stall_tracking = 0U;
    st.stalled = 0U;
}

void LocalOdom_UpdateStall(float cmd_v_mm_s, float cmd_w_rad_s, uint32_t now_ms)
{
    uint8_t moving_cmd = (uint8_t)(fabsf(cmd_v_mm_s) >= STALL_CMD_V_MM_S ||
                                   fabsf(cmd_w_rad_s) >= STALL_CMD_W_RAD_S);
    if (!moving_cmd) {
        LocalOdom_ResetStall(now_ms);
        return;
    }
    if (!stall_tracking) {
        stall_anchor_dist = st.dist_mm;
        stall_anchor_yaw = st.yaw_unwrapped;
        stall_anchor_ms = now_ms;
        stall_tracking = 1U;
        st.stalled = 0U;
        return;
    }
    if (fabsf(st.dist_mm - stall_anchor_dist) >= STALL_PROGRESS_MM ||
        fabsf(st.yaw_unwrapped - stall_anchor_yaw) >= STALL_PROGRESS_RAD) {
        stall_anchor_dist = st.dist_mm;
        stall_anchor_yaw = st.yaw_unwrapped;
        stall_anchor_ms = now_ms;
        st.stalled = 0U;
        return;
    }
    if ((uint32_t)(now_ms - stall_anchor_ms) >= LOCAL_ODOM_STALL_MS) {
        st.stalled = 1U;
    }
}

uint8_t LocalOdom_IsStalled(void) { return st.stalled; }

void LocalOdom_RememberHome(float rel_bearing_rad, uint32_t now_ms)
{
    home_yaw_rad = LocalOdom_WrapAngle(st.yaw_rad + rel_bearing_rad);
    home_seen_ms = now_ms;
    st.home_valid = 1U;
}

uint8_t LocalOdom_GetHomeTurn(float *turn_rad, uint32_t now_ms)
{
    if (!st.home_valid || !turn_rad) return 0U;
    if ((uint32_t)(now_ms - home_seen_ms) > LOCAL_ODOM_HOME_MAX_AGE_MS) {
        st.home_valid = 0U;
        return 0U;
    }
    *turn_rad = LocalOdom_WrapAngle(home_yaw_rad - st.yaw_rad);
    return 1U;
}

#include "pose.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define WHEEL_MM_PER_DEG (PI * 65.0f / 360.0f) /* 轮径65mm：电机输出轴每转1°的车轮路程。 */
#define GYRO_RAD_PER_LSB ((PI / 180.0f) / BOARD_IMU_GYRO_LSB_PER_DPS)
#define BIAS_MS 3000U
#define ZONE_GAIN 0.2f       /* 每帧只吸收20%的定位偏差。 */
#define ZONE_STEP_MM 30.0f   /* 单帧X、Y各最多修正30mm。 */
#define HISTORY_SIZE 32U    /* 最多保留最近32次主循环的位姿。 */
#define TILT_SETTLE_MS 5000U /* 离开减速带5秒后，重力重新参与倾角估计。 */
#define GRAVITY_GAIN 0.02f

typedef struct { float degree; uint32_t ms; } WheelPoint;
typedef struct { Pose pose; uint32_t ms; } PosePoint;
static Pose current, zone_pose[2], frame_reference;
static uint32_t frame_ms;
static uint8_t frame_valid, vision_seen;
static WheelPoint wheel[2][2]; /* [轮][前一次、当前]；用于同一时刻插值。 */
static PosePoint history[HISTORY_SIZE];
/* crossing记住上一轮是否仍在减速带；离开后的第一对轮数据只用来重新定基准。 */
static uint8_t calibrated, crossing, history_next, history_count;
static float gyro_bias[3], bias_sum[3], paired_deg[2], roll_rad, pitch_rad;
static uint32_t bias_start, bias_count, last_imu_ms, paired_ms, vision_generation;
static uint32_t tilt_settle_ms;
static uint8_t tilt_settling;

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(value, limit));
}

void Pose_Init(Pose start, const Pose own_zones[2])
{
    /* 出生位姿和己方两处安置区坐标由比赛配置提供，定位不推断己方颜色。 */
    current = start;
    frame_valid = vision_seen = 0;
    memcpy(zone_pose, own_zones, sizeof zone_pose);
    memset(wheel, 0, sizeof wheel);
    memset(history, 0, sizeof history);
    calibrated = crossing = history_next = history_count = 0;
    memset(gyro_bias, 0, sizeof gyro_bias);
    memset(bias_sum, 0, sizeof bias_sum);
    paired_deg[0] = paired_deg[1] = roll_rad = pitch_rad = 0;
    tilt_settle_ms = 0; tilt_settling = 0;
    bias_start = bias_count = last_imu_ms = paired_ms = vision_generation = 0;
}

static void accept_imu(uint8_t stationary, uint32_t now_ms)
{
    BoardImuSample s;
    /* Take取走一组新采样；无新样本时不能重复积分同一次陀螺仪读数。 */
    if (!BoardImu_Take(&s)) return;
    if (!calibrated) {
        /* 围挡动作或小车移动时重新开始计时；只用静止样本求零偏。 */
        if (!stationary) {
            bias_start = bias_count = 0;
            memset(bias_sum, 0, sizeof bias_sum);
            return;
        }
        if (!bias_count) bias_start = s.ms; /* 从第一份合格静止样本计满3秒。 */
        for (unsigned i = 0; i < 3; ++i) bias_sum[i] += s.gyro[i];
        ++bias_count;
        if (s.ms - bias_start >= BIAS_MS) {
            for (unsigned i = 0; i < 3; ++i)
                gyro_bias[i] = bias_sum[i] / (float)bias_count;
            calibrated = 1;
            last_imu_ms = s.ms;
            /* 无减速带开局时也须在校零后启用重力倾角修正，防止 roll/pitch 持续漂移。 */
            tilt_settle_ms = s.ms;
            tilt_settling = 1;
        }
        return;
    }
    uint32_t dt = s.ms - last_imu_ms; /* 使用采样时刻，不使用主循环运行时刻。 */
    last_imu_ms = s.ms;
    if (dt && dt < 100U) { /* 采样间隔异常时不把空缺时间全算成匀速转动。 */
        /* 传感器 [Y,-X,Z] 是车体 [前,左,上]；倾斜时不能只积分传感器Z轴。 */
        float p = ((float)s.gyro[1] - gyro_bias[1]) * GYRO_RAD_PER_LSB;
        float q = -((float)s.gyro[0] - gyro_bias[0]) * GYRO_RAD_PER_LSB;
        float r = ((float)s.gyro[2] - gyro_bias[2]) * GYRO_RAD_PER_LSB;
        float seconds = (float)dt * 0.001f;
        float sn = sinf(roll_rad), cs = cosf(roll_rad);
        float horizontal = q * sn + r * cs;
        float cp = cosf(pitch_rad);
        /* 只在可行驶倾角内使用欧拉角公式；接近90°俯仰时不更新偏航。 */
        if (fabsf(cp) > 0.2f) {
            current.theta_rad = remainderf(current.theta_rad + horizontal / cp * seconds,
                                           2.0f * PI);
            roll_rad += (p + tanf(pitch_rad) * horizontal) * seconds;
        }
        pitch_rad += (q * cs - r * sn) * seconds;
    }
    if (tilt_settling && (int32_t)(now_ms - tilt_settle_ms) >= (int32_t)TILT_SETTLE_MS) {
        /* 减速带后等待车稳定；之后也按实测倾角更新，不假设始终竖直。
         * 加速度模长接近1g时，重力才可缓慢修正横滚/俯仰。 */
        float ax = s.accel[1], ay = -(float)s.accel[0], az = s.accel[2];
        float norm2 = ax * ax + ay * ay + az * az;
        float g2 = BOARD_IMU_ACCEL_LSB_PER_G * BOARD_IMU_ACCEL_LSB_PER_G;
        if (norm2 > 0.64f * g2 && norm2 < 1.44f * g2) {
            float roll_g = atan2f(ay, az);
            float pitch_g = atan2f(-ax, sqrtf(ay * ay + az * az));
            roll_rad += GRAVITY_GAIN * remainderf(roll_g - roll_rad, 2.0f * PI);
            pitch_rad += GRAVITY_GAIN * (pitch_g - pitch_rad);
        }
    }
}

static void read_wheels(void)
{
    float deg[2]; uint32_t ms[2];
    if (!BoardWheels_Feedback(deg, ms)) return;
    for (unsigned i = 0; i < 2; ++i) {
        /* 驱动给的是累计角度；同一时间戳代表同一笔反馈，不重复推进。 */
        if (ms[i] != wheel[i][1].ms) {
            wheel[i][0] = wheel[i][1];
            wheel[i][1] = (WheelPoint){deg[i], ms[i]};
        }
    }
}

static uint8_t at_time(unsigned i, uint32_t at, float *degree)
{
    WheelPoint a = wheel[i][0], b = wheel[i][1];
    /* 只在两次真实反馈夹住的时间内插值，不用旧速度向未来外推。 */
    if (!a.ms || !b.ms || (int32_t)(at - a.ms) < 0 || (int32_t)(at - b.ms) > 0 || b.ms == a.ms) return 0;
    *degree = a.degree + (b.degree - a.degree) *
              (float)(at - a.ms) / (float)(b.ms - a.ms);
    return 1;
}

static void accept_wheels(uint8_t bumps)
{
    read_wheels();
    /* 配对时刻取两轮较旧的最新采样时刻；另一轮在前后两次反馈间插值。 */
    uint32_t at = (int32_t)(wheel[0][1].ms - wheel[1][1].ms) < 0 ? wheel[0][1].ms : wheel[1][1].ms;
    float matched[2];
    if (!at || !at_time(0, at, &matched[0]) || !at_time(1, at, &matched[1])) return;
    if (!paired_ms || bumps || crossing) {
        /* 开局颠簸段的计数一律丢弃；离开减速带后的第一对反馈重记零点。 */
        paired_deg[0] = matched[0]; paired_deg[1] = matched[1];
        paired_ms = at;
        return;
    }
    /* 反馈间隔小于半个tick周期；有符号差支持49.7天回绕。 */
    if ((int32_t)(at - paired_ms) <= 0) return;
    float left = (matched[0] - paired_deg[0]) * WHEEL_MM_PER_DEG;
    float right = -(matched[1] - paired_deg[1]) * WHEEL_MM_PER_DEG;
    /* 右轮物理安装镜像；两个正向车轮位移平均得到车体前进距离。 */
    float distance = 0.5f * (left + right);
    current.x_mm += distance * cosf(current.theta_rad);
    current.y_mm += distance * sinf(current.theta_rad);
    paired_deg[0] = matched[0]; paired_deg[1] = matched[1];
    paired_ms = at;
}

static void save_history(uint32_t now_ms)
{
    /* 环形快照供视觉帧发布时刻查询；只覆盖最旧项，不分配动态内存。 */
    history[history_next] = (PosePoint){current, now_ms};
    history_next = (history_next + 1U) % HISTORY_SIZE;
    if (history_count < HISTORY_SIZE) ++history_count;
}

static uint8_t pose_at(uint32_t ms, Pose *pose)
{
    /* 视觉时间是通信层的发布时间；不冒充相机曝光时间。 */
    for (unsigned n = 0; n < history_count; ++n) {
        unsigned i = (history_next + HISTORY_SIZE - 1U - n) % HISTORY_SIZE;
        if ((int32_t)(ms - history[i].ms) >= 0) {
            /* 倒序取不晚于该帧发布时间的最近位姿。 */
            *pose = history[i].pose;
            return 1;
        }
    }
    return 0;
}

static void accept_zone(const CommVisionFrame *vision)
{
    if (!vision || (!vision_seen && !vision->generation) ||
        (vision_seen && vision->generation == vision_generation)) return;
    vision_seen = 1;
    frame_valid = 0;
    frame_ms = vision->rx_ms;
    vision_generation = vision->generation; /* 同一帧只执行一次纠偏。 */
    if (vision->count > COMM_MAX_TARGETS) return; /* 故障帧不是安置区观测。 */
    if (!pose_at(vision->rx_ms, &frame_reference)) return;
    frame_valid = 1;
    const CommVisionTarget *chosen = 0;
    int64_t nearest = INT64_MAX;
    for (unsigned i = 0; i < vision->count; ++i) {
        const CommVisionTarget *t = &vision->targets[i];
        if (t->type < 4U || t->type > COMM_TYPE_MAX) continue;
        int64_t range = (int64_t)t->x_mm * t->x_mm + (int64_t)t->y_mm * t->y_mm;
        if (range < nearest) { nearest = range; chosen = t; }
    }
    if (!chosen) return;
    const Pose landmark = zone_pose[chosen->type - 4U]; /* 4物资区，5伤员区。 */
    /* 用车体自身航向投影安置区中心，视觉只修正位置。 */
    const float c = cosf(frame_reference.theta_rad), s = sinf(frame_reference.theta_rad);
    const float measured_x = landmark.x_mm - c * chosen->x_mm + s * chosen->y_mm;
    const float measured_y = landmark.y_mm - s * chosen->x_mm - c * chosen->y_mm;
    const float dx = clamp(ZONE_GAIN * (measured_x - frame_reference.x_mm), ZONE_STEP_MM);
    const float dy = clamp(ZONE_GAIN * (measured_y - frame_reference.y_mm), ZONE_STEP_MM);
    current.x_mm += dx;
    current.y_mm += dy;
    /* 本次纠偏同步到历史和该帧参考，避免world使用纠偏前坐标。
     * 地标测量从该帧发布时刻起才有效，只改写不早于frame_ms的历史；
     * 不追溯修改更早的位姿，避免把后验修正当成过去观测。 */
    for(unsigned i=0;i<history_count;i++) {
        if((int32_t)(history[i].ms-frame_ms)<0) continue;
        history[i].pose.x_mm+=dx; history[i].pose.y_mm+=dy;
    }
    frame_reference.x_mm+=dx; frame_reference.y_mm+=dy;
}

void Pose_Step(uint32_t now_ms, uint8_t stationary, uint8_t bumps,
               const CommVisionFrame *vision)
{
    /* 姿态先更新，轮位移再按当前航向投影；视觉只对最终位姿做一次修正。 */
    if (bumps) {
        tilt_settling = 0;
    } else if (crossing) {
        tilt_settle_ms = now_ms;
        tilt_settling = 1;
    }
    accept_imu(stationary, now_ms);
    if (!calibrated) return;
    accept_wheels(bumps);
    crossing = bumps;
    save_history(now_ms);
    accept_zone(vision);
}
Pose Pose_Get(void) { return current; }
uint8_t Pose_Calibrated(void) { return calibrated; }
void Pose_OpeningDistance(float distance_mm)
{
    /* 减速带段没有可信轮里程，只使用开局动作标定出的前进距离。 */
    current.x_mm += distance_mm * cosf(current.theta_rad);
    current.y_mm += distance_mm * sinf(current.theta_rad);
}

uint8_t Pose_VisionReference(const CommVisionFrame *vision, Pose *reference)
{
    if(!vision || !reference || !frame_valid || vision->generation!=vision_generation ||
       vision->rx_ms!=frame_ms) return 0;
    *reference=frame_reference;
    return 1;
}
void Pose_GetOwnZones(Pose own_zones[2])
{
    memcpy(own_zones,zone_pose,sizeof zone_pose);
}

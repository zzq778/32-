#ifndef LOCAL_ODOM_H
#define LOCAL_ODOM_H

#include <stdint.h>

/* 零世界坐标局部里程与惯导模块：
 * 仅维护 IMU 航向角、双轮相对前进里程、实测线/角速度、L1 实时堵转检测
 * 以及“最近一次看到己方安置区”的纯 IMU 方向记忆。 */

#define LOCAL_ODOM_PI 3.14159265358979323846f
#define LOCAL_ODOM_STALL_MS 450U
#define LOCAL_ODOM_HOME_MAX_AGE_MS 60000U

typedef struct {
    float yaw_rad;         /* 归一化到 (-pi, pi] 的当前 IMU 航向角（逆时针为正） */
    float yaw_unwrapped;   /* 连续累计航向角（无 ±pi 跳变，供转角闭环直接相减） */
    float dist_mm;         /* 累计前进里程（mm，后退减小） */
    float vel_mm_s;        /* 编码器实测线速度（mm/s） */
    float omega_rad_s;     /* IMU 实测角速度（rad/s） */
    uint8_t calibrated;    /* 1 = 静止 3 秒陀螺零偏标定完成 */
    uint8_t stalled;       /* 1 = L1 编码器+IMU 实时堵转触发 */
    uint8_t home_valid;    /* 1 = 已记住己方安置区 IMU 方向 */
} LocalOdomState;

void LocalOdom_Init(void);

/* 主循环每轮调用：stationary=1 表示开局校零静止阶段。 */
void LocalOdom_Step(uint32_t now_ms, uint8_t stationary);

/* 获取只读状态快照。 */
LocalOdomState LocalOdom_Get(void);
uint8_t LocalOdom_Calibrated(void);

/* L1 实时堵转监控（由运动控制层喂入当前指令速度）。 */
void LocalOdom_UpdateStall(float cmd_v_mm_s, float cmd_w_rad_s, uint32_t now_ms);
void LocalOdom_ResetStall(uint32_t now_ms);
uint8_t LocalOdom_IsStalled(void);

/* 记住己方安置区相对车头方位角（左正，rad）；返回转朝该方向的最短弧（rad）。 */
void LocalOdom_RememberHome(float rel_bearing_rad, uint32_t now_ms);
uint8_t LocalOdom_GetHomeTurn(float *turn_rad, uint32_t now_ms);

/* 工具函数：角度归一化到 (-pi, pi]。 */
float LocalOdom_WrapAngle(float rad);

#endif /* LOCAL_ODOM_H */

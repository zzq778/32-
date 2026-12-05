#ifndef TEST_NEW_HW_H
#define TEST_NEW_HW_H
#include <stdint.h>

/* 新工程硬件在环测试：只推进通信、轮速查询、IMU、OLED 和定位视觉纠偏。
 * 不调用 Startup_Step/Motion_Tick，不使能电机，不启动舵机 PWM。
 * 该结构体放在固定顺序的 32 位字段里，便于 ST-Link 直接读回并解析。 */

#define TEST_NEW_HW_MAGIC 0x48575431U /* "HWT1" */

typedef struct {
    uint32_t magic;
    uint32_t loops;
    uint32_t now_ms;

    uint32_t comm_generation;
    uint32_t comm_count;
    int32_t  target_type;       /* -1: count=0 或 0xFF；否则 targets[0] */
    int32_t  target_x_mm;
    int32_t  target_y_mm;
    int32_t  target_yaw_cdeg;
    uint32_t frame_rx_ms;

    uint32_t pose_calibrated;
    float    pose_x_mm;
    float    pose_y_mm;
    float    pose_theta_rad;

    uint32_t wheel_ok;
    float    wheel_deg[2];
    uint32_t wheel_ms[2];
    uint32_t wheel_enabled;
    uint32_t wheel_enable_failed;

    uint32_t imu_calibrated;
    uint32_t oled_draws;
    uint32_t error;

    /* 上电 I2C1 诊断：HAL_OK=0, ERROR=1, BUSY=2, TIMEOUT=3。 */
    uint32_t imu_bus_clear;
    uint32_t imu_ready68;
    uint32_t imu_ready69;
    uint32_t imu_block_who_status;
    uint32_t imu_who;
    uint32_t imu_block_raw_status;

    /* 电机使能/零速握手：只验证回包，不产生位移。 */
    uint32_t enable_phase;
    uint32_t enable_ack_seen;
    uint32_t enable_on_ms;
    uint32_t enable_off_ms;
} TestNewHwTelemetry;

extern volatile TestNewHwTelemetry g_test_new_hw;

void TestNewHw_Init(uint32_t now_ms);
void TestNewHw_Tick(uint32_t now_ms);

#endif

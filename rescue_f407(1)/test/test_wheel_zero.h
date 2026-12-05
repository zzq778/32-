#ifndef TEST_WHEEL_ZERO_H
#define TEST_WHEEL_ZERO_H

#include <stdint.h>

#define TEST_WHEEL_ZERO_MAGIC 0x575A4552U /* 'WZER' */

typedef struct {
    uint32_t magic;
    uint32_t loops;
    uint32_t now_ms;
    uint32_t state;
    uint32_t stop_reason;
    uint32_t enabled;
    uint32_t enable_failed;
    uint32_t feedback_ok;
    uint32_t enable_retries;
    float base_deg[2];
    float trans_deg[2];
    float final_deg[2];
    float left_stop_delta_deg;
    float right_move_delta_deg;
    uint32_t error_injected;
    uint32_t error_seen;
} TestWheelZeroTelemetry;

/* stop_reason：0=未结束，1=单轮零目标通过，2=使能失败，
 * 3=无位置反馈，4=左轮未停住，5=右轮未继续，6=超时。 */
extern volatile TestWheelZeroTelemetry g_test_wheel_zero;

void TestWheelZero_Init(uint32_t now_ms);
void TestWheelZero_Tick(uint32_t now_ms);

#endif /* TEST_WHEEL_ZERO_H */

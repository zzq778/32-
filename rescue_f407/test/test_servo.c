/**
 * @file test_servo.c
 * @brief 围挡舵机非阻塞台架序列实现。
 *
 * 仅测试构建（BUILD_TESTS=ON）编译；生产 main.c 不引用。
 */
#include "test_servo.h"
#include "enclosure.h"

/* 上电到第一次请求 DOWN 的等待：Enclosure_Init 的 2.5 s 动作 + 1 s 余量。 */
#define TEST_SERVO_BOOT_SETTLE_MS   3500U
/* DOWN 到位后保持时间，便于观察机构。 */
#define TEST_SERVO_HOLD_MS          2000U

typedef enum {
    TEST_SERVO_WAIT_BOOT = 0,
    TEST_SERVO_WAIT_DOWN,
    TEST_SERVO_HOLD_DOWN,
    TEST_SERVO_WAIT_UP,
    TEST_SERVO_DONE
} TestServoPhase;

static TestServoPhase s_phase;
static uint32_t s_phase_ms;

void TestServo_Init(uint32_t now_ms)
{
    s_phase = TEST_SERVO_WAIT_BOOT;
    s_phase_ms = now_ms;
}

void TestServo_Step(uint32_t now_ms)
{
    switch (s_phase) {
    case TEST_SERVO_WAIT_BOOT:
        if ((uint32_t)(now_ms - s_phase_ms) < TEST_SERVO_BOOT_SETTLE_MS) {
            break;
        }
        if (Enclosure_GetState() != ENCLOSURE_UP) {
            s_phase_ms = now_ms;
            break;
        }
        if (Enclosure_Request((uint8_t)ENCLOSURE_DOWN, now_ms)) {
            s_phase = TEST_SERVO_WAIT_DOWN;
        } else {
            s_phase_ms = now_ms;
        }
        break;

    case TEST_SERVO_WAIT_DOWN:
        if (Enclosure_GetState() == ENCLOSURE_DOWN) {
            s_phase = TEST_SERVO_HOLD_DOWN;
            s_phase_ms = now_ms;
        }
        break;

    case TEST_SERVO_HOLD_DOWN:
        if ((uint32_t)(now_ms - s_phase_ms) < TEST_SERVO_HOLD_MS) {
            break;
        }
        if (Enclosure_Request((uint8_t)ENCLOSURE_UP, now_ms)) {
            s_phase = TEST_SERVO_WAIT_UP;
        } else {
            s_phase_ms = now_ms;
        }
        break;

    case TEST_SERVO_WAIT_UP:
        if (Enclosure_GetState() == ENCLOSURE_UP) {
            s_phase = TEST_SERVO_DONE;
        }
        break;

    case TEST_SERVO_DONE:
    default:
        break;
    }
}

uint8_t TestServo_Done(void)
{
    return (s_phase == TEST_SERVO_DONE) ? 1U : 0U;
}

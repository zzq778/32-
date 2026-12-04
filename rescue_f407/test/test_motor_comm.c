/**
 * @file test_motor_comm.c
 * @brief USART2 电机总线非阻塞探测实现。
 *
 * 仅发送版本查询 0x1F，不运动。仅测试构建（BUILD_TESTS=ON）编译。
 */
#include "test_motor_comm.h"
#include "board_motor.h"

#define TEST_MOTOR_START_DELAY_MS   1000U
#define TEST_MOTOR_RETRY_MS          100U
#define TEST_MOTOR_REPLY_TIMEOUT_MS  100U
#define TEST_MOTOR_GAP_MS            200U

#define TEST_MOTOR_CMD_VERSION       0x1FU
#define TEST_MOTOR_REPLY_VERSION_LEN 7U

typedef enum {
    TEST_MOTOR_WAIT_START = 0,
    TEST_MOTOR_SEND_ADDR1,
    TEST_MOTOR_WAIT_ADDR1,
    TEST_MOTOR_GAP,
    TEST_MOTOR_SEND_ADDR2,
    TEST_MOTOR_WAIT_ADDR2,
    TEST_MOTOR_DONE
} TestMotorPhase;

static TestMotorPhase s_phase;
static uint32_t s_phase_ms;
static uint32_t s_reply_start_ms;
static uint8_t s_result;

static uint8_t send_version(uint8_t address)
{
    uint8_t cmd[3];

    cmd[0] = address;
    cmd[1] = TEST_MOTOR_CMD_VERSION;
    cmd[2] = 0x6BU;

    return BoardMotor_Start(cmd, (uint16_t)sizeof(cmd),
                            TEST_MOTOR_REPLY_VERSION_LEN);
}

static uint8_t reply_ok(const uint8_t *rx, uint16_t len, uint8_t address)
{
    return (uint8_t)((len == TEST_MOTOR_REPLY_VERSION_LEN) &&
                     (rx[0] == address) &&
                     (rx[1] == TEST_MOTOR_CMD_VERSION) &&
                     (rx[6] == 0x6BU));
}

void TestMotorComm_Init(uint32_t now_ms)
{
    BoardMotor_Init();
    s_phase = TEST_MOTOR_WAIT_START;
    s_phase_ms = now_ms;
    s_reply_start_ms = now_ms;
    s_result = 0U;
}

void TestMotorComm_Step(uint32_t now_ms)
{
    uint8_t rx[BOARD_MOTOR_RX_MAX];
    uint16_t rx_len = 0U;

    switch (s_phase) {
    case TEST_MOTOR_WAIT_START:
        if ((uint32_t)(now_ms - s_phase_ms) >= TEST_MOTOR_START_DELAY_MS) {
            s_phase = TEST_MOTOR_SEND_ADDR1;
            s_phase_ms = now_ms;
        }
        break;

    case TEST_MOTOR_SEND_ADDR1:
        if ((uint32_t)(now_ms - s_phase_ms) < TEST_MOTOR_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        if (!BoardMotor_IsBusy() && (send_version(1U) != 0U)) {
            s_phase = TEST_MOTOR_WAIT_ADDR1;
            s_reply_start_ms = now_ms;
        }
        break;

    case TEST_MOTOR_WAIT_ADDR1:
        if (BoardMotor_Poll(rx, (uint16_t)sizeof(rx), &rx_len)) {
            if (reply_ok(rx, rx_len, 1U)) {
                s_result |= TEST_MOTOR_ADDR1_OK;
            }
            s_phase = TEST_MOTOR_GAP;
            s_phase_ms = now_ms;
        } else if ((uint32_t)(now_ms - s_reply_start_ms) >=
                   TEST_MOTOR_REPLY_TIMEOUT_MS) {
            BoardMotor_Cancel();
            s_phase = TEST_MOTOR_GAP;
            s_phase_ms = now_ms;
        }
        break;

    case TEST_MOTOR_GAP:
        if ((uint32_t)(now_ms - s_phase_ms) >= TEST_MOTOR_GAP_MS) {
            s_phase = TEST_MOTOR_SEND_ADDR2;
            s_phase_ms = now_ms;
        }
        break;

    case TEST_MOTOR_SEND_ADDR2:
        if ((uint32_t)(now_ms - s_phase_ms) < TEST_MOTOR_RETRY_MS) {
            break;
        }
        s_phase_ms = now_ms;
        if (!BoardMotor_IsBusy() && (send_version(2U) != 0U)) {
            s_phase = TEST_MOTOR_WAIT_ADDR2;
            s_reply_start_ms = now_ms;
        }
        break;

    case TEST_MOTOR_WAIT_ADDR2:
        if (BoardMotor_Poll(rx, (uint16_t)sizeof(rx), &rx_len)) {
            if (reply_ok(rx, rx_len, 2U)) {
                s_result |= TEST_MOTOR_ADDR2_OK;
            }
            s_phase = TEST_MOTOR_DONE;
        } else if ((uint32_t)(now_ms - s_reply_start_ms) >=
                   TEST_MOTOR_REPLY_TIMEOUT_MS) {
            BoardMotor_Cancel();
            s_phase = TEST_MOTOR_DONE;
        }
        break;

    case TEST_MOTOR_DONE:
    default:
        break;
    }
}

uint8_t TestMotorComm_Done(void)
{
    return (s_phase == TEST_MOTOR_DONE) ? 1U : 0U;
}

uint8_t TestMotorComm_Result(void)
{
    return s_result;
}

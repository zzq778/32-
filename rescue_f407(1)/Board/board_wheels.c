#include "board_wheels.h"
#include "board_motor.h"
#include <math.h>
#include <string.h>

/* 机械参数沿用旧基线；方向0/1仅表示电机串口方向，不是车体坐标方向。 */
#define WHEEL_DIAMETER_MM 65.0f
#define MOTOR_GEAR_RATIO   1.0f
#define REPLY_TIMEOUT_MS  20U
#define POLL_PERIOD_MS    20U

typedef enum { TX_STOP_BOTH, TX_STOP_LEFT, TX_STOP_RIGHT,
               TX_ENABLE_LEFT, TX_ENABLE_RIGHT,
               TX_SPEED_BOTH, TX_SPEED_LEFT, TX_SPEED_RIGHT,
               TX_POSITION_LEFT, TX_POSITION_RIGHT } Command;
static float desired[2], degrees_cache[2];
static uint32_t sample_ms[2], started_ms, poll_ms;
static uint8_t enabled, enabled_ack, enable_failed, enable_dirty, speed_dirty,
               speed_tries, stop_mask, stop_tries[2], waiting, sent_function;
static Command sent;
static uint8_t next_wheel;
/* 使能改为逐轮单独发命令：广播运动命令默认只有地址1回包，无法确认右轮。
 * enable_phase: 0=左轮待发/待确认，1=右轮待发/待确认，2=本轮完成。 */
static uint8_t enable_phase, enable_ack[2], enable_sent_value;

void BoardWheels_Init(void)
{
    BoardMotor_Init();
    memset(desired, 0, sizeof desired);
    memset(degrees_cache, 0, sizeof degrees_cache);
    memset(sample_ms, 0, sizeof sample_ms);
    enabled = enabled_ack = enable_failed = 0;
    enable_dirty = 0; speed_dirty = 0; speed_tries = 0; stop_mask = 3U;
    stop_tries[0] = stop_tries[1] = 0U;
    waiting = 0; next_wheel = 0;
    enable_phase = 2;
    enable_ack[0] = enable_ack[1] = 0;
    enable_sent_value = 0;
    started_ms = poll_ms = 0;
}

void BoardWheels_Enable(uint8_t value)
{
    value = value ? 1U : 0U;
    /* 使能失败后再次请求 1 时允许重试；否则 Motion 会一直看到旧的失败标志。 */
    if (enabled != value || (value && enable_failed)) {
        enabled = value;
        enabled_ack = 0;
        enable_failed = 0;
        enable_dirty = 1;
        enable_phase = 0;
        enable_ack[0] = enable_ack[1] = 0;
        /* 先显式停止，再改变使能状态；避免电机复位后沿用上次速度目标。 */
        stop_mask = 3U;
        stop_tries[0] = stop_tries[1] = 0U;
        /* 只在下发非零目标时发速度；零目标用 FE 98 停止，不发 F6 0 RPM。 */
        speed_tries = 0U;
        speed_dirty = (uint8_t)(enabled &&
            (desired[0] != 0.0f || desired[1] != 0.0f));
    }
}

uint8_t BoardWheels_Enabled(void) { return enabled && enabled_ack; }
uint8_t BoardWheels_EnableFailed(void) { return enable_failed; }

void BoardWheels_Set(float left_mm_s, float right_mm_s)
{
    float old_left = desired[0];
    float old_right = desired[1];

    if (old_left == left_mm_s && old_right == right_mm_s) return;

    desired[0] = left_mm_s;
    desired[1] = right_mm_s;

    /* 单轮变成零目标时，只给该轮发自己的 FE 98；另一轮仍可继续转。 */
    if (left_mm_s == 0.0f && old_left != 0.0f) {
        stop_mask |= 1U;
        stop_tries[0] = 0U;
    }
    if (right_mm_s == 0.0f && old_right != 0.0f) {
        stop_mask |= 2U;
        stop_tries[1] = 0U;
    }

    if (left_mm_s == 0.0f && right_mm_s == 0.0f) {
        /* 两轮都零：一次广播停止两轮；F6 0 RPM 在部分固件上不是可靠停止。 */
        stop_mask = 3U;
        stop_tries[0] = stop_tries[1] = 0U;
        speed_dirty = 0;
    } else {
        speed_tries = 0U;
        speed_dirty = 1;
    }
}

static uint16_t rpm_of(float mm_s)
{
    float rpm = fabsf(mm_s) * (60.0f / (3.14159265f * WHEEL_DIAMETER_MM * MOTOR_GEAR_RATIO));
    return rpm >= 3000.0f ? 3000U : (uint16_t)(rpm + 0.5f);
}

static uint8_t issue(Command cmd)
{
    uint8_t bytes[16];
    uint16_t count, reply_len;
    if (cmd == TX_STOP_BOTH) {
        for (unsigned i = 0; i < 2; ++i) {
            unsigned p = i * 5U;
            bytes[p] = (uint8_t)(i + 1U); bytes[p+1] = 0xFE;
            bytes[p+2] = 0x98; bytes[p+3] = 0;
            bytes[p+4] = 0x6B;
        }
        count = 10; reply_len = 4; sent_function = 0xFE;
    } else if (cmd == TX_STOP_LEFT || cmd == TX_STOP_RIGHT) {
        /* 单轮零目标只停这一轮，不能用广播把另一轮也停掉。 */
        uint8_t wheel = cmd == TX_STOP_LEFT ? 0U : 1U;
        bytes[0] = (uint8_t)(wheel + 1U); bytes[1] = 0xFE;
        bytes[2] = 0x98; bytes[3] = 0;
        bytes[4] = 0x6B;
        count = 5; reply_len = 4; sent_function = 0xFE;
        return BoardMotor_Start(bytes, count, reply_len);
    } else if (cmd == TX_ENABLE_LEFT || cmd == TX_ENABLE_RIGHT) {
        /* 逐轮单发，地址2也会回包；广播使能只有地址1回包，无法验证右轮。 */
        uint8_t wheel = cmd == TX_ENABLE_LEFT ? 0U : 1U;
        bytes[0] = (uint8_t)(wheel + 1U); bytes[1] = 0xF3;
        bytes[2] = 0xAB; bytes[3] = enabled;
        bytes[4] = 0; bytes[5] = 0x6B;
        count = 6; reply_len = 4; sent_function = 0xF3;
        return BoardMotor_Start(bytes, count, reply_len);
    } else if (cmd == TX_SPEED_BOTH) {
        for (unsigned i = 0; i < 2; ++i) {
            uint16_t rpm = rpm_of(desired[i]);
            unsigned p = i * 8U;
            bytes[p] = (uint8_t)(i + 1U); bytes[p+1] = 0xF6;
            bytes[p+2] = (uint8_t)((desired[i] < 0) ^ (i == 1));
            bytes[p+3] = (uint8_t)(rpm >> 8); bytes[p+4] = (uint8_t)rpm;
            bytes[p+5] = 0; bytes[p+6] = 0; bytes[p+7] = 0x6B;
        }
        count = 16; reply_len = 4; sent_function = 0xF6;
    } else if (cmd == TX_SPEED_LEFT || cmd == TX_SPEED_RIGHT) {
        /* 另一轮目标为零；只给非零轮发 F6，不用 F6 0 RPM 代替停止。 */
        uint8_t wheel = cmd == TX_SPEED_LEFT ? 0U : 1U;
        uint16_t rpm = rpm_of(desired[wheel]);
        bytes[0] = (uint8_t)(wheel + 1U); bytes[1] = 0xF6;
        bytes[2] = (uint8_t)((desired[wheel] < 0) ^ (wheel == 1U));
        bytes[3] = (uint8_t)(rpm >> 8); bytes[4] = (uint8_t)rpm;
        bytes[5] = 0; bytes[6] = 0; bytes[7] = 0x6B;
        count = 8; reply_len = 4; sent_function = 0xF6;
        return BoardMotor_Start(bytes, count, reply_len);
    } else {
        uint8_t wheel = cmd == TX_POSITION_LEFT ? 0U : 1U;
        bytes[0] = wheel + 1U; bytes[1] = 0x36; bytes[2] = 0x6B;
        count = 3; reply_len = 8; sent_function = 0x36;
        return BoardMotor_Start(bytes, count, reply_len);
    }
    return BoardMotor_StartBroadcast(bytes, count, reply_len);
}

/* 停止命令超时/总线错误时最多再补发两次，避免单次丢包后轮子继续转。 */
static void retry_stop(Command cmd)
{
    if (cmd == TX_STOP_BOTH || cmd == TX_STOP_LEFT) {
        if (stop_tries[0] < 2U) {
            stop_tries[0]++;
            stop_mask |= 1U;
        }
    }
    if (cmd == TX_STOP_BOTH || cmd == TX_STOP_RIGHT) {
        if (stop_tries[1] < 2U) {
            stop_tries[1]++;
            stop_mask |= 2U;
        }
    }
}

/* 速度命令丢回包时最多再补发两次；Motion 的同一目标不会再次触发 Set。 */
static void retry_speed(void)
{
    if ((desired[0] == 0.0f && desired[1] == 0.0f) ||
        (speed_tries >= 2U)) {
        return;
    }
    speed_tries++;
    speed_dirty = 1U;
}

void BoardWheels_Tick(uint32_t now_ms)
{
    uint8_t reply[BOARD_MOTOR_RX_MAX];
    uint16_t len;
    if (waiting) {
        /* USART2 错误已在中断里置标志；这里统一结束事务，不在中断里动 HAL。 */
        if (BoardMotor_TakeError()) {
            BoardMotor_Cancel();
            if (sent == TX_ENABLE_LEFT || sent == TX_ENABLE_RIGHT) {
                enabled_ack = 0;
                enable_failed = enabled ? 1U : 0U;
                enable_dirty = 0;
                enable_phase = 2;
                stop_mask = 3U;
                stop_tries[0] = stop_tries[1] = 0U;
            } else if (sent == TX_STOP_BOTH ||
                       sent == TX_STOP_LEFT || sent == TX_STOP_RIGHT) {
                retry_stop(sent);
            } else if (sent == TX_SPEED_BOTH ||
                       sent == TX_SPEED_LEFT || sent == TX_SPEED_RIGHT) {
                retry_speed();
            }
            waiting = 0;
            return;
        }

        if (BoardMotor_Poll(reply, sizeof reply, &len)) {
            if (sent == TX_ENABLE_LEFT || sent == TX_ENABLE_RIGHT) {
                uint8_t wheel = sent == TX_ENABLE_LEFT ? 0U : 1U;
                uint8_t ok = (uint8_t)(len == 4U && reply[0] == wheel + 1U &&
                    reply[1] == 0xF3U && reply[3] == 0x6BU);
                /* 使能要求状态0x02；失能只要求有效回包。 */
                if (enabled) ok = (uint8_t)(ok && reply[2] == 0x02U);
                if (enable_sent_value != enabled) {
                    /* 等回包期间使能目标变了：旧回包作废，从停止重新开始。 */
                    enabled_ack = 0;
                    enable_dirty = 1;
                    enable_phase = 0;
                    enable_ack[0] = enable_ack[1] = 0;
                } else if (!ok) {
                    enabled_ack = 0;
                    enable_failed = enabled ? 1U : 0U;
                    enable_dirty = 0;
                    enable_phase = 2;
                    stop_mask = 3U;
                    stop_tries[0] = stop_tries[1] = 0U;
                } else {
                    enable_ack[wheel] = 1;
                    if (wheel == 0U) {
                        enable_phase = 1;
                    } else {
                        enable_phase = 2;
                        enabled_ack = (uint8_t)(enabled && enable_ack[0] && enable_ack[1]);
                        enable_failed = (uint8_t)(enabled && !enabled_ack);
                        enable_dirty = 0;
                    }
                }
            } else if (sent_function == 0xFEU || sent_function == 0xF6U) {
                /* Both broadcast commands receive one ACK from address 1. */
                uint8_t address = (sent == TX_STOP_RIGHT || sent == TX_SPEED_RIGHT) ? 2U : 1U;
                uint8_t ok = (uint8_t)(len == 4U && reply[0] == address &&
                    reply[1] == sent_function && reply[2] == 0x02U && reply[3] == 0x6BU);
                if (!ok) {
                    if (sent_function == 0xFEU) retry_stop(sent);
                    else retry_speed();
                } else if (sent_function == 0xF6U) {
                    speed_tries = 0U;
                }
            } else {
                uint8_t address = sent == TX_POSITION_RIGHT ? 2U : 1U;
                if (len == 8U && reply[0] == address && reply[1] == sent_function &&
                    reply[2] <= 1U && reply[7] == 0x6B && sent >= TX_POSITION_LEFT) {
                    uint32_t raw = ((uint32_t)reply[3] << 24) | ((uint32_t)reply[4] << 16) |
                                   ((uint32_t)reply[5] << 8) | reply[6];
                    unsigned wheel = sent == TX_POSITION_LEFT ? 0U : 1U;
                    degrees_cache[wheel] = (reply[2] ? -(float)raw : (float)raw) * (360.0f / 65536.0f);
                    sample_ms[wheel] = BoardMotor_LastRxTick();
                }
            }
            waiting = 0;
        } else if (now_ms - started_ms >= REPLY_TIMEOUT_MS) {
            BoardMotor_Cancel();
            if (sent == TX_ENABLE_LEFT || sent == TX_ENABLE_RIGHT) {
                enabled_ack = 0;
                enable_failed = enabled ? 1U : 0U;
                enable_dirty = 0;
                enable_phase = 2;
                stop_mask = 3U;
                stop_tries[0] = stop_tries[1] = 0U;
            } else if (sent == TX_STOP_BOTH ||
                       sent == TX_STOP_LEFT || sent == TX_STOP_RIGHT) {
                retry_stop(sent);
            } else if (sent == TX_SPEED_BOTH ||
                       sent == TX_SPEED_LEFT || sent == TX_SPEED_RIGHT) {
                retry_speed();
            }
            waiting = 0;
        }
        return;
    }
    if (BoardMotor_IsBusy()) return;
    Command next;
    /* 停车优先级最高：使能/变速前先确认上一目标不会续跑。 */
    if (stop_mask == 3U) next = TX_STOP_BOTH;
    else if (stop_mask & 1U) next = TX_STOP_LEFT;
    else if (stop_mask & 2U) next = TX_STOP_RIGHT;
    else if (enable_dirty) {
        if (enable_phase == 0U) next = TX_ENABLE_LEFT;
        else if (enable_phase == 1U) next = TX_ENABLE_RIGHT;
        else { enable_dirty = 0; return; }
    }
    else if (BoardWheels_Enabled() && speed_dirty) {
        if (desired[0] != 0.0f && desired[1] != 0.0f) next = TX_SPEED_BOTH;
        else if (desired[0] != 0.0f) next = TX_SPEED_LEFT;
        else if (desired[1] != 0.0f) next = TX_SPEED_RIGHT;
        else { speed_dirty = 0; return; }
    }
    else if (now_ms - poll_ms >= POLL_PERIOD_MS) next = next_wheel ? TX_POSITION_RIGHT : TX_POSITION_LEFT;
    else return;
    if (!issue(next)) return;
    sent = next;
    started_ms = now_ms;
    waiting = 1;
    if (next == TX_ENABLE_LEFT || next == TX_ENABLE_RIGHT)
        enable_sent_value = enabled;
    if (next == TX_STOP_BOTH) stop_mask = 0U;
    else if (next == TX_STOP_LEFT) stop_mask &= (uint8_t)~1U;
    else if (next == TX_STOP_RIGHT) stop_mask &= (uint8_t)~2U;
    else if (next == TX_SPEED_BOTH || next == TX_SPEED_LEFT || next == TX_SPEED_RIGHT)
        speed_dirty = 0;
    else if (next == TX_POSITION_LEFT || next == TX_POSITION_RIGHT) {
        next_wheel ^= 1U; poll_ms = now_ms;
    }
}

uint8_t BoardWheels_Feedback(float degrees[2], uint32_t rx_ms[2])
{
    if (!sample_ms[0] || !sample_ms[1] || !degrees || !rx_ms) return 0;
    for (unsigned i = 0; i < 2; ++i) {
        degrees[i] = degrees_cache[i]; rx_ms[i] = sample_ms[i];
    }
    return 1;
}

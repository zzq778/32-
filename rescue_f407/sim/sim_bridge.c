/* 本机 SIL 仿真桥接层：把 100% 真实 STM32 C 代码编成 DLL，供 Python 2D 物理世界驱动。 */
#include <stdint.h>
#include <string.h>

/* 直接包含真实 comm_nano.c（使用 test/host_stub 下的最小 HAL 类型定义） */
#include "../Core/comm/comm_nano.c"

#include "enclosure.h"
#include "pwm_servo.h"
#include "board_imu.h"
#include "board_wheels.h"
#include "local_odom.h"
#include "motion_ctrl.h"
#include "vision_view.h"
#include "mission.h"

/* HAL / DMA 仿真桩（供 comm_nano.c 使用） */
UART_HandleTypeDef huart3 = {USART3};
DMA_HandleTypeDef hdma_usart3_rx;
static uint8_t *s_sim_dma_buf = NULL;
static uint16_t s_sim_dma_pos = 0U;

uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
void Error_Handler(void) {}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,
                                               uint8_t *pData, uint16_t Size)
{
    (void)huart;
    s_sim_dma_buf = pData;
    s_sim_dma_pos = 0U;
    hdma_usart3_rx.remaining = Size;
    return HAL_OK;
}

/* 舵机底层 PWM 桩（enclosure.c 计时状态机为 100% 真实代码） */
void PWM_Servo_Init(uint16_t s1_us, uint16_t s2_us) { (void)s1_us; (void)s2_us; }
void PWM_Servo_SetBoth(uint16_t s1_us, uint16_t s2_us) { (void)s1_us; (void)s2_us; }

/* 板级 IMU 与轮控桩 */
static BoardImuSample s_imu_sample;
static uint8_t s_imu_ready;
static float s_wheel_deg[2];
static uint32_t s_wheel_ms[2];
static uint8_t s_wheel_valid;
static float s_cmd_left_mm_s;
static float s_cmd_right_mm_s;
static uint8_t s_wheels_enabled;

uint8_t BoardImu_Take(BoardImuSample *sample)
{
    if (!s_imu_ready || !sample) return 0U;
    *sample = s_imu_sample;
    s_imu_ready = 0U;
    return 1U;
}

void BoardWheels_Set(float left_mm_s, float right_mm_s)
{
    s_cmd_left_mm_s = left_mm_s;
    s_cmd_right_mm_s = right_mm_s;
}

void BoardWheels_Enable(uint8_t value) { s_wheels_enabled = value ? 1U : 0U; }
uint8_t BoardWheels_Enabled(void) { return s_wheels_enabled; }
uint8_t BoardWheels_EnableFailed(void) { return 0U; }

uint8_t BoardWheels_Feedback(float degrees[2], uint32_t rx_ms[2])
{
    if (!s_wheel_valid || !degrees || !rx_ms) return 0U;
    degrees[0] = s_wheel_deg[0];
    degrees[1] = s_wheel_deg[1];
    rx_ms[0] = s_wheel_ms[0];
    rx_ms[1] = s_wheel_ms[1];
    return 1U;
}

#ifdef _WIN32
#define SIM_API __declspec(dllexport)
#else
#define SIM_API
#endif

SIM_API void sim_init(uint8_t start_pose_id, uint32_t now_ms)
{
    s_imu_ready = 0U;
    s_wheel_valid = 0U;
    s_wheel_deg[0] = s_wheel_deg[1] = 0.0f;
    s_wheel_ms[0] = s_wheel_ms[1] = 0U;
    s_cmd_left_mm_s = s_cmd_right_mm_s = 0.0f;
    s_wheels_enabled = 0U;

    comm_init();
    Enclosure_Init(now_ms);
    LocalOdom_Init();
    MotionCtrl_Init();
    Mission_SetStartPoseId(start_pose_id);
    Mission_Init(now_ms);
}

SIM_API void sim_push_uart(const uint8_t *data, uint16_t len)
{
    if (!s_sim_dma_buf || !data || len == 0U) return;
    for (uint16_t i = 0U; i < len; ++i) {
        s_sim_dma_buf[s_sim_dma_pos] = data[i];
        s_sim_dma_pos = (uint16_t)((s_sim_dma_pos + 1U) % COMM_DMA_RING_SIZE);
        hdma_usart3_rx.remaining = s_sim_dma_pos
            ? (uint16_t)(COMM_DMA_RING_SIZE - s_sim_dma_pos)
            : (uint16_t)COMM_DMA_RING_SIZE;
        if (s_sim_dma_pos == 512U || s_sim_dma_pos == 0U) {
            HAL_UARTEx_RxEventCallback(&huart3, 0U);
        }
    }
    HAL_UARTEx_RxEventCallback(&huart3, 0U);
}

SIM_API void sim_step(uint32_t now_ms,
                      int16_t ax, int16_t ay, int16_t az,
                      int16_t gx, int16_t gy, int16_t gz,
                      float left_deg, float right_deg,
                      uint8_t has_wheel_fb,
                      float *out_left_mm_s,
                      float *out_right_mm_s,
                      uint8_t *out_claw_state)
{
    s_imu_sample.accel[0] = ax;
    s_imu_sample.accel[1] = ay;
    s_imu_sample.accel[2] = az;
    s_imu_sample.gyro[0] = gx;
    s_imu_sample.gyro[1] = gy;
    s_imu_sample.gyro[2] = gz;
    s_imu_sample.ms = now_ms;
    s_imu_ready = 1U;

    if (has_wheel_fb) {
        s_wheel_deg[0] = left_deg;
        s_wheel_deg[1] = right_deg;
        s_wheel_ms[0] = now_ms;
        s_wheel_ms[1] = now_ms;
        s_wheel_valid = 1U;
    }

    comm_step(now_ms);
    Enclosure_Tick(now_ms);
    LocalOdom_Step(now_ms, Mission_IsCalibrating());
    MotionCtrl_Tick(now_ms);
    Mission_Step(now_ms);

    if (out_left_mm_s) *out_left_mm_s = s_wheels_enabled ? s_cmd_left_mm_s : 0.0f;
    if (out_right_mm_s) *out_right_mm_s = s_wheels_enabled ? s_cmd_right_mm_s : 0.0f;
    if (out_claw_state) *out_claw_state = (uint8_t)Enclosure_GetState();
}

SIM_API void sim_get_status(MissionStatus *out)
{
    if (out) *out = *Mission_GetStatus();
}

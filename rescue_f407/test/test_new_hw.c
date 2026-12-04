#include "test_new_hw.h"
#include "comm_nano.h"
#include "board_wheels.h"
#include "board_imu.h"
#include "board_oled.h"
#include "field_config.h"
#include "pose.h"
#include <stdio.h>
#include <string.h>

#define OLED_DRAW_MS 500U

volatile TestNewHwTelemetry g_test_new_hw;
static uint32_t draw_ms;
static uint8_t enable_phase;

void TestNewHw_Init(uint32_t now_ms)
{
    TestNewHwTelemetry *t = (TestNewHwTelemetry *)&g_test_new_hw;
    memset(t, 0, sizeof *t);
    t->magic = TEST_NEW_HW_MAGIC;
    t->target_type = -1;

    comm_init();
    BoardWheels_Init();
    /* BoardImu_Init 内部已做 I2C1 总线恢复。 */
    t->imu_bus_clear = 0xFFFFFFFFU;
    /* 诊断字段本轮不跑阻塞读，避免污染 IT 测试；0xFFFFFFFF 表示未执行。 */
    t->imu_ready68 = 0xFFFFFFFFU;
    t->imu_ready69 = 0xFFFFFFFFU;
    t->imu_block_who_status = 0xFFFFFFFFU;
    t->imu_block_raw_status = 0xFFFFFFFFU;
    BoardImu_Init(now_ms);
    BoardOled_Init();

    /* 测试用原点；己方安置区与生产共用 field_config，避免两套坐标。 */
    Field_Init(Field_GetOwnSide());
    Pose zones[2];
    Field_GetOwnZonePoses(zones);
    Pose_Init((Pose){0.0f, 0.0f, 0.0f}, zones);

    BoardOled_Clear();
    BoardOled_Text(0, 0, "HWT NEW");
    BoardOled_Text(0, 1, "WAIT CAL");
    draw_ms = now_ms;
}

void TestNewHw_Tick(uint32_t now_ms)
{
    TestNewHwTelemetry *t = (TestNewHwTelemetry *)&g_test_new_hw;
    /* 6 s 使能、8 s 失能；轮速目标始终为 0，只验证广播使能回包，不产生位移。 */
    if (now_ms >= 6000U && enable_phase == 0U) {
        BoardWheels_Enable(1U);
        enable_phase = 1U;
        t->enable_on_ms = now_ms;
    }
    if (now_ms >= 8000U && enable_phase == 1U) {
        BoardWheels_Enable(0U);
        enable_phase = 2U;
        t->enable_off_ms = now_ms;
    }
    comm_step(now_ms);
    BoardWheels_Tick(now_ms);
    BoardImu_Tick(now_ms);
    BoardOled_Tick();
    /* 静止、不过减速带；视觉帧仍按生产路径进入 Pose 的安置区纠偏。 */
    Pose_Step(now_ms, 1U, 0U, comm_frame());

    const CommVisionFrame *f = comm_frame();
    Pose p = Pose_Get();
    float deg[2] = {0.0f, 0.0f};
    uint32_t ms[2] = {0U, 0U};
    uint8_t wheel_ok = BoardWheels_Feedback(deg, ms);

    t->loops++;
    t->now_ms = now_ms;
    t->comm_generation = f->generation;
    t->comm_count = f->count;
    t->frame_rx_ms = f->rx_ms;

    if ((f->count > 0U) && (f->count <= COMM_MAX_TARGETS)) {
        const CommVisionTarget *v = &f->targets[0];
        t->target_type = v->type;
        t->target_x_mm = v->x_mm;
        t->target_y_mm = v->y_mm;
        t->target_yaw_cdeg = v->yaw_cdeg;
    } else {
        t->target_type = (f->count == 0xFFU) ? -2 : -1;
        t->target_x_mm = 0;
        t->target_y_mm = 0;
        t->target_yaw_cdeg = 0;
    }

    t->pose_calibrated = Pose_Calibrated();
    t->imu_calibrated = Pose_Calibrated();
    t->pose_x_mm = p.x_mm;
    t->pose_y_mm = p.y_mm;
    t->pose_theta_rad = p.theta_rad;

    t->wheel_ok = wheel_ok;
    if (wheel_ok) {
        t->wheel_deg[0] = deg[0];
        t->wheel_deg[1] = deg[1];
        t->wheel_ms[0] = ms[0];
        t->wheel_ms[1] = ms[1];
    }
    t->wheel_enabled = BoardWheels_Enabled();
    t->wheel_enable_failed = BoardWheels_EnableFailed();
    t->enable_phase = enable_phase;
    if (t->wheel_enabled) t->enable_ack_seen = 1U;

    if (now_ms - draw_ms >= OLED_DRAW_MS) {
        char line[24];
        draw_ms = now_ms;
        BoardOled_Clear();
        snprintf(line, sizeof line, "HWT %u", (unsigned)(now_ms / 1000U));
        BoardOled_Text(0, 0, line);
        snprintf(line, sizeof line, "G%u C%u", (unsigned)f->generation,
                 (unsigned)f->count);
        BoardOled_Text(0, 1, line);
        snprintf(line, sizeof line, "CAL%u", (unsigned)t->pose_calibrated);
        BoardOled_Text(0, 2, line);
        snprintf(line, sizeof line, "X%d Y%d", (int)p.x_mm, (int)p.y_mm);
        BoardOled_Text(0, 3, line);
        snprintf(line, sizeof line, "T%d %d %d", (int)t->target_type,
                 (int)t->target_x_mm, (int)t->target_y_mm);
        BoardOled_Text(0, 4, line);
        snprintf(line, sizeof line, "Y%d", (int)t->target_yaw_cdeg);
        BoardOled_Text(0, 5, line);
        snprintf(line, sizeof line, "W%u %d %d", (unsigned)wheel_ok,
                 (int)deg[0], (int)deg[1]);
        BoardOled_Text(0, 6, line);
        snprintf(line, sizeof line, "EN%u ACK%u", (unsigned)t->wheel_enabled,
                 (unsigned)BoardWheels_Enabled());
        BoardOled_Text(0, 7, line);
        t->oled_draws++;
    }
}

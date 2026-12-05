/* 宿主单测：vision_view 解锁、高分打分、无蓝块半径过滤、可见己方区剔除、爪口安检、蓝块挡路与子区预对准 */
#include "vision_view.h"
#include "local_odom.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static CommVisionFrame g_frame;
const CommVisionFrame *comm_frame(void) { return &g_frame; }
uint8_t BoardImu_Take(BoardImuSample *s) { (void)s; return 0U; }
uint8_t BoardWheels_Feedback(float deg[2], uint32_t ms[2]) { (void)deg; (void)ms; return 0U; }

static void reset_frame(uint32_t rx_ms)
{
    memset(&g_frame, 0, sizeof g_frame);
    g_frame.generation = 1U;
    g_frame.rx_ms = rx_ms;
}

static void add_target(uint8_t type, int16_t x, int16_t y, int16_t yaw_cdeg)
{
    g_frame.targets[g_frame.count++] = (CommVisionTarget){type, x, y, yaw_cdeg};
}

int main(void)
{
    LocalOdom_Init();
    VisionBlock blk;
    VisionZone zn;

    /* 1. 未解锁只选绿块；即使旁边 60mm 有蓝块也不过滤（符合实场需求） */
    reset_frame(1000U);
    add_target(2U, 300, 0, 0);    /* 橙块更近，但未解锁不可选 */
    add_target(0U, 500, 20, 0);   /* 绿块 */
    add_target(3U, 550, 50, 0);   /* 紧邻绿块的蓝块(距离仅58mm) */
    const CommVisionFrame *f = VisionView_FreshFrame(1100U);
    assert(f != NULL);
    assert(VisionView_SelectBlock(f, 0U, &blk));
    assert(blk.type == 0U && fabsf(blk.x_mm - 500.0f) < 1.0f);

    /* 2. 已解锁后，同距离优先选高分橙块(15) > 黑块(10) > 绿块(5) */
    assert(VisionView_SelectBlock(f, 1U, &blk));
    assert(blk.type == 2U);

    /* 3. 可见己方安置区内的已放块自动剔除（纯相对坐标，无世界坐标） */
    reset_frame(1200U);
    add_target(4U, 1000, 0, 0);   /* 物资子区中心在正前 1000mm，法线朝前(0°) */
    add_target(0U, 1020, 30, 0);  /* 位于物资子区内的绿块 -> 应剔除 */
    add_target(0U, 600, 0, 0);    /* 场内绿块 -> 应选中 */
    f = VisionView_FreshFrame(1250U);
    assert(VisionView_SelectBlock(f, 0U, &blk));
    assert(fabsf(blk.x_mm - 600.0f) < 1.0f);

    /* 4. 正六边形爪口安检(中心144,0)：爪口外蓝块放行，爪口内蓝块否决，伤员混载否决 */
    reset_frame(1300U);
    add_target(0U, 144, 0, 0);    /* 正六边形中心绿块 */
    add_target(3U, 144, 95, 0);   /* 爪口外蓝块(y=95 > 74.5) -> 允许抓 */
    uint8_t cnt = 0U;
    assert(VisionView_CheckClawPocket(&g_frame, 0U, 0U, &cnt) == POCKET_OK);
    assert(cnt == 1U);

    add_target(3U, 150, 30, 0);   /* 爪口内蓝块 -> 硬否决! */
    assert(VisionView_CheckClawPocket(&g_frame, 0U, 1U, &cnt) == POCKET_REJECT_DANGER);

    reset_frame(1350U);
    add_target(2U, 144, 0, 0);    /* 伤员 */
    add_target(0U, 155, 20, 0);   /* 混入绿块 -> 伤员必须单独转运，否决! */
    assert(VisionView_CheckClawPocket(&g_frame, 2U, 1U, &cnt) == POCKET_REJECT_RULE);

    /* 5. 回家防正前顶蓝块：蓝块在正前偏右 -> 建议左绕(+1) */
    reset_frame(1400U);
    add_target(3U, 300, -40, 0);
    assert(VisionView_BlueBlockingFront(&g_frame) == +1);

    /* 6. 子区入口法线预对准点解算 */
    reset_frame(1500U);
    add_target(5U, 1000, 0, 0);   /* 伤员区在正前 1000mm，法线朝 +X (0°) */
    assert(VisionView_FindZone(&g_frame, 5U, 380.0f, &zn));
    assert(fabsf(zn.pre_x_mm - 620.0f) < 1.0f && fabsf(zn.pre_y_mm) < 1.0f);

    puts("test_vision_view PASSED: unlock, score, no-blue-radius, own-zone filter, pocket check, blue avoid, zone pre-align");
    return 0;
}

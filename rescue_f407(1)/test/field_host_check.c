/* 主机检查：场地区域、己方区域和投放接近/停靠点的几何定义。 */
#include "field_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define NEAR(a,b) (fabsf((a)-(b)) < 0.01f)

int main(void)
{
    /* 上侧己方：物资在左、伤员在右。 */
    Field_Init(FIELD_SIDE_UPPER);
    const FieldRect *m = Field_GetSubZone(FIELD_ZONE_OWN_MATERIAL);
    const FieldRect *c = Field_GetSubZone(FIELD_ZONE_OWN_CASUALTY);
    assert(m && c);
    assert(NEAR(m->x_min, -300) && NEAR(m->x_max, 0));
    assert(NEAR(m->y_min, 1200) && NEAR(m->y_max, 1500));
    assert(NEAR(c->x_min, 0) && NEAR(c->x_max, 300));
    assert(NEAR(c->y_min, 1200) && NEAR(c->y_max, 1500));

    /* 硬边界是两个子区的精确并集，不额外外扩。 */
    const FieldRect *own_safe = Field_GetSafeZone(0);
    assert(own_safe);
    assert(NEAR(own_safe->x_min, -300) && NEAR(own_safe->x_max, 300));
    assert(NEAR(own_safe->y_min, 1200) && NEAR(own_safe->y_max, 1500));

    Pose zones[2];
    Field_GetOwnZonePoses(zones);
    assert(NEAR(zones[0].x_mm, -150) && NEAR(zones[0].y_mm, 1350));
    assert(NEAR(zones[0].theta_rad, FIELD_PI * 0.5f));
    assert(NEAR(zones[1].x_mm, 150) && NEAR(zones[1].y_mm, 1350));

    Pose p;

    /* 四个子区各有停靠点：车头前缘正好到子区内边缘 y=1200，轮轴 y=1124.00(车头76mm)。 */
    Pose drop;
    assert(Field_GetDropPose(FIELD_ZONE_OWN_MATERIAL, &drop));
    assert(NEAR(drop.x_mm, -150) && NEAR(drop.y_mm, 1124.00f));
    assert(NEAR(drop.theta_rad, FIELD_PI * 0.5f));
    assert(Field_GetDropPose(FIELD_ZONE_OWN_CASUALTY, &drop));
    assert(NEAR(drop.x_mm, 150) && NEAR(drop.y_mm, 1124.00f));
    assert(NEAR(drop.theta_rad, FIELD_PI * 0.5f));
    assert(Field_GetDropPose(FIELD_ZONE_OPP_MATERIAL, &drop));
    assert(NEAR(drop.x_mm, 150) && NEAR(drop.y_mm, -1124.00f));
    assert(NEAR(drop.theta_rad, -FIELD_PI * 0.5f));
    assert(Field_GetDropPose(FIELD_ZONE_OPP_CASUALTY, &drop));
    assert(NEAR(drop.x_mm, -150) && NEAR(drop.y_mm, -1124.00f));
    assert(NEAR(drop.theta_rad, -FIELD_PI * 0.5f));

    /* 视觉类型 4 物资、5 伤员；当前只发己方。 */
    assert(Field_GetOwnZonePoseForVisionType(4, &p));
    assert(NEAR(p.x_mm, -150));
    assert(Field_GetOwnZonePoseForVisionType(5, &p));
    assert(NEAR(p.x_mm, 150));
    assert(!Field_GetOwnZonePoseForVisionType(6, &p));
    assert(!Field_GetOwnZonePoseForVisionType(7, &p));
    assert(Field_GetOwnZonePoseForVisionType(3, &p) == 0);

    /* 下侧镜像：物资在右、伤员在左，投放点 y 取负。 */
    Field_Init(FIELD_SIDE_LOWER);
    m = Field_GetSubZone(FIELD_ZONE_OWN_MATERIAL);
    assert(m && NEAR(m->x_min, 0) && NEAR(m->x_max, 300));
    assert(NEAR(m->y_min, -1500) && NEAR(m->y_max, -1200));
    assert(Field_GetDropPose(FIELD_ZONE_OWN_MATERIAL, &drop));
    assert(NEAR(drop.x_mm, 150) && NEAR(drop.y_mm, -1124.00f));
    assert(NEAR(drop.theta_rad, -FIELD_PI * 0.5f));
    assert(Field_GetDropPose(FIELD_ZONE_OWN_CASUALTY, &drop));
    assert(NEAR(drop.x_mm, -150) && NEAR(drop.y_mm, -1124.00f));
    assert(Field_GetDropPose(FIELD_ZONE_OPP_MATERIAL, &drop));
    assert(NEAR(drop.x_mm, -150) && NEAR(drop.y_mm, 1124.00f));
    assert(Field_GetDropPose(FIELD_ZONE_OPP_CASUALTY, &drop));
    assert(NEAR(drop.x_mm, 150) && NEAR(drop.y_mm, 1124.00f));

    puts("field passed: zones, four drop stops, 1cm tolerance");
    return 0;
}

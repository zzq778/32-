#include "field_config.h"

/* 子区尺寸：物资/伤员各300x300，上侧y=1200~1500，下侧y=-1500~-1200。 */
#define ZONE_CENTER_Y_MM 1350.0f

static FieldRect sub[FIELD_ZONE_COUNT];
static FieldRect safe[2];
static Pose own_poses[2];

/* 现场只改这一行：FIELD_SIDE_BLUE 或 FIELD_SIDE_RED。
 * 必须在 Field_Init/Startup_Init 之前生效。 */
uint8_t g_field_own_side = FIELD_OWN_SIDE;

void Field_SetOwnSide(uint8_t own_side)
{
    if (own_side == FIELD_SIDE_UPPER || own_side == FIELD_SIDE_LOWER) {
        g_field_own_side = own_side;
    }
}

uint8_t Field_GetOwnSide(void)
{
    return g_field_own_side;
}

static FieldRect make_rect(float x_min, float x_max, float y_min, float y_max)
{
    return (FieldRect){x_min, x_max, y_min, y_max};
}

void Field_Init(uint8_t own_side)
{
    /* 场上固定布局：上侧物资在左、伤员在右；下侧物资在右、伤员在左。
     * 颜色只决定己方/对方，不改变场地几何。 */
    own_side = (own_side == FIELD_SIDE_LOWER) ? FIELD_SIDE_LOWER : FIELD_SIDE_UPPER;
    g_field_own_side = own_side;
    const FieldRect upper_material = make_rect(-300.0f, 0.0f,
                                               FIELD_ZONE_INNER_EDGE_MM, FIELD_HALF_MM);
    const FieldRect upper_casualty = make_rect(0.0f, 300.0f,
                                               FIELD_ZONE_INNER_EDGE_MM, FIELD_HALF_MM);
    const FieldRect lower_material = make_rect(0.0f, 300.0f,
                                               -FIELD_HALF_MM, -FIELD_ZONE_INNER_EDGE_MM);
    const FieldRect lower_casualty = make_rect(-300.0f, 0.0f,
                                               -FIELD_HALF_MM, -FIELD_ZONE_INNER_EDGE_MM);
    /* 硬边界取两个300x300子区的精确并集，不加外扩。 */
    const FieldRect upper_safe = make_rect(-300.0f, 300.0f,
                                           FIELD_ZONE_INNER_EDGE_MM, FIELD_HALF_MM);
    const FieldRect lower_safe = make_rect(-300.0f, 300.0f,
                                           -FIELD_HALF_MM, -FIELD_ZONE_INNER_EDGE_MM);

    if (own_side == FIELD_SIDE_LOWER) {
        sub[FIELD_ZONE_OWN_MATERIAL] = lower_material;
        sub[FIELD_ZONE_OWN_CASUALTY] = lower_casualty;
        sub[FIELD_ZONE_OPP_MATERIAL] = upper_material;
        sub[FIELD_ZONE_OPP_CASUALTY] = upper_casualty;
        safe[0] = lower_safe;
        safe[1] = upper_safe;
        own_poses[0] = (Pose){150.0f, -ZONE_CENTER_Y_MM, -FIELD_PI * 0.5f};
        own_poses[1] = (Pose){-150.0f, -ZONE_CENTER_Y_MM, -FIELD_PI * 0.5f};
    } else {
        sub[FIELD_ZONE_OWN_MATERIAL] = upper_material;
        sub[FIELD_ZONE_OWN_CASUALTY] = upper_casualty;
        sub[FIELD_ZONE_OPP_MATERIAL] = lower_material;
        sub[FIELD_ZONE_OPP_CASUALTY] = lower_casualty;
        safe[0] = upper_safe;
        safe[1] = lower_safe;
        own_poses[0] = (Pose){-150.0f, ZONE_CENTER_Y_MM, FIELD_PI * 0.5f};
        own_poses[1] = (Pose){150.0f, ZONE_CENTER_Y_MM, FIELD_PI * 0.5f};
    }
}

const FieldRect *Field_GetSubZone(FieldZoneId id)
{
    if ((unsigned)id >= FIELD_ZONE_COUNT) return 0;
    return &sub[id];
}

const FieldRect *Field_GetSafeZone(uint8_t opponent)
{
    if (opponent > 1U) return 0;
    return &safe[opponent];
}

void Field_GetOwnZonePoses(Pose own_zones[2])
{
    if (!own_zones) return;
    own_zones[0] = own_poses[0];
    own_zones[1] = own_poses[1];
}

uint8_t Field_GetDropPose(FieldZoneId id, Pose *pose)
{
    const FieldRect *zone = Field_GetSubZone(id);
    if (!zone || !pose) return 0;
    const float sign = (zone->y_min > 0.0f) ? 1.0f : -1.0f;
    pose->x_mm = 0.5f * (zone->x_min + zone->x_max);
    /* 车头前缘正好到子区内边缘，轮轴仍在区域外。 */
    pose->y_mm = sign * (FIELD_ZONE_INNER_EDGE_MM - FIELD_FRONT_OVERHANG_MM);
    pose->theta_rad = sign * FIELD_PI * 0.5f;
    return 1;
}

uint8_t Field_GetOwnZonePoseForVisionType(uint8_t type, Pose *pose)
{
    /* 协议约定视觉只发己方安置区：4物资区，5伤员区。 */
    if (!pose || type < 4U || type > COMM_TYPE_MAX) return 0;
    *pose = own_poses[type - 4U];
    return 1;
}

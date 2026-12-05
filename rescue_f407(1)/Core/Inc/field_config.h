#ifndef FIELD_CONFIG_H
#define FIELD_CONFIG_H
#include <stdint.h>
#include "pose.h"

/* 场地中心为原点，X 正向为 0 航向，逆时针为正，长度毫米。
 * 以下几何是 2026-11-17 确认的单一配置源；现场尺寸变化只改本文件。 */
#define FIELD_HALF_MM 1500.0f
/* 颜色约定：上侧=红，下侧=蓝。默认己方放置区为蓝色（下侧）。
 * FIELD_OWN_SIDE 只是默认值；现场随机抽签时改 g_field_own_side 初值，
 * 或在 Field_Init/Startup_Init 之前调用 Field_SetOwnSide()。 */
#define FIELD_SIDE_UPPER 0U
#define FIELD_SIDE_LOWER 1U
#define FIELD_SIDE_RED FIELD_SIDE_UPPER
#define FIELD_SIDE_BLUE FIELD_SIDE_LOWER
#define FIELD_OWN_SIDE FIELD_SIDE_BLUE
#define FIELD_PI 3.14159265358979323846f

/* 车头前缘到轮轴的距离（实车平整车头实测 76 mm）；投放停靠点由它反推轮轴位置。 */
#define FIELD_FRONT_OVERHANG_MM 76.0f
/* 上/下侧子区靠场内的一边。 */
#define FIELD_ZONE_INNER_EDGE_MM 1200.0f
/* 停靠判定容差：不追求完美，落点误差在 1 cm 内即可接受。 */
#define FIELD_DROP_TOL_MM 10.0f

typedef enum {
    FIELD_ZONE_OWN_MATERIAL = 0,
    FIELD_ZONE_OWN_CASUALTY,
    FIELD_ZONE_OPP_MATERIAL,
    FIELD_ZONE_OPP_CASUALTY,
    FIELD_ZONE_COUNT
} FieldZoneId;

typedef struct {
    float x_min, x_max, y_min, y_max;
} FieldRect;

/* own_side 必须与场地配置一致；只决定哪两个子区是己方。 */
extern uint8_t g_field_own_side;
void Field_SetOwnSide(uint8_t own_side);
uint8_t Field_GetOwnSide(void);
void Field_Init(uint8_t own_side);
/* 己方/对方物资、伤员各自300x300子区。 */
const FieldRect *Field_GetSubZone(FieldZoneId id);
/* opponent=0 己方安置区，1 对方安置区；矩形是两个300x300子区的精确并集。 */
const FieldRect *Field_GetSafeZone(uint8_t opponent);
/* 输出与 Pose_Init 一致的顺序：[0]物资区、[1]伤员区；朝向朝区内（上侧+90°、下侧−90°）；视觉区域yaw须采用同一轴定义。 */
void Field_GetOwnZonePoses(Pose own_zones[2]);
/* 投放停靠点：车头前缘正好到子区内边缘（上侧 y=1200），轮轴在区外。
 * 具体 x/朝向后续可再调整；当前取子区中心、车头朝区内。 */
uint8_t Field_GetDropPose(FieldZoneId id, Pose *pose);
/* 视觉类型4为物资区、5为伤员区；当前协议约定只发己方。 */
uint8_t Field_GetOwnZonePoseForVisionType(uint8_t type, Pose *pose);

#endif

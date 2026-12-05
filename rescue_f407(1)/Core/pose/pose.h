#ifndef POSE_H
#define POSE_H
#include <stdint.h>
#include "comm_nano.h"
/* 场地中心为原点；角度0指向场地X正向，逆时针为正。长度毫米，角度弧度。
 * 视觉车体系原点为车体定位原点，X前、Y左；视觉端负责相机外参补偿。 */
typedef struct { float x_mm, y_mm, theta_rad; } Pose;
/* own_zones: [0]己方物资区，[1]己方伤员区的场地位姿。
 * 视觉只发送己方安置区；定位不维护队伍颜色。 */
void Pose_Init(Pose start, const Pose own_zones[2]);
/* stationary: 车静止且围挡动作结束；bumps: 正在过减速带。
 * now_ms 与视觉帧 rx_ms 均使用 HAL tick。缺少视觉帧不影响里程推算。 */
void Pose_Step(uint32_t now_ms, uint8_t stationary, uint8_t bumps,
               const CommVisionFrame *vision);
Pose Pose_Get(void);
/* 返回最近已处理帧的发布时刻参考，包含该帧纠偏；无对应历史返回0。
 * 必须在Pose_Step之后调用；以帧号和时间双重匹配，不使用当前车姿顶替。 */
uint8_t Pose_VisionReference(const CommVisionFrame *vision, Pose *reference);
void Pose_GetOwnZones(Pose own_zones[2]);
uint8_t Pose_Calibrated(void);
/* 开局动作结束时调用一次，输入实车标定的冲出距离。 */
void Pose_OpeningDistance(float distance_mm);
#endif

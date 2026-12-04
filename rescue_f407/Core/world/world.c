#include "world.h"
#include <math.h>
#include <string.h>
#define PI 3.14159265358979323846f
static WorldSnapshot world;
static uint8_t received;
/* 结构有效但定位参考尚未建立时保留同一帧，下一轮再试；
 * 这样World_Step即使先于Pose_Step调用，也不会把该帧永久消费成NO_POSE。 */
static uint8_t pose_pending;
Pose World_BodyToField(Pose reference, Pose body)
{
    float c=cosf(reference.theta_rad), s=sinf(reference.theta_rad);
    return (Pose){reference.x_mm+c*body.x_mm-s*body.y_mm,
                  reference.y_mm+s*body.x_mm+c*body.y_mm,
                  remainderf(reference.theta_rad+body.theta_rad,2*PI)};
}
Pose World_FieldToBody(Pose reference, Pose field)
{
    float c=cosf(reference.theta_rad), s=sinf(reference.theta_rad);
    float dx=field.x_mm-reference.x_mm, dy=field.y_mm-reference.y_mm;
    return (Pose){c*dx+s*dy,-s*dx+c*dy,
                  remainderf(field.theta_rad-reference.theta_rad,2*PI)};
}
void World_Init(const Pose own_zones[2])
{
    memset(&world,0,sizeof world);
    memcpy(world.own_zones,own_zones,sizeof world.own_zones);
    received=0;
    pose_pending=0;
}
static void publish_snapshot(const CommVisionFrame *vision)
{
    /* 调用前world.reference已由同帧定位参考填好。 */
    world.block_count=world.zone_count=0;
    for(unsigned i=0;i<vision->count;i++) {
        const CommVisionTarget *t=&vision->targets[i];
        WorldTarget *out=t->type<=3 ? &world.blocks[world.block_count++] :
                                    &world.zones[world.zone_count++];
        out->type=t->type;
        out->body=(Pose){t->x_mm,t->y_mm,0.0f};
        out->field=World_BodyToField(world.reference,out->body);
    }
    world.status=WORLD_READY;
}
void World_Step(uint32_t now_ms,const CommVisionFrame *vision)
{
    /* 通信初始化的全零快照不是收到的空帧；帧号回绕后0仍是有效帧号。 */
    if(vision && (received || vision->generation!=0) &&
       (!received || vision->generation!=world.generation)) {
        received=1;
        world.generation=vision->generation; world.rx_ms=vision->rx_ms;
        world.block_count=world.zone_count=0;
        world.reference=(Pose){0,0,0};
        world.status=WORLD_FAULT;
        pose_pending=0;
        if(vision->count<=COMM_MAX_TARGETS) {
            /* 整帧检查后才发布，不让半帧数据成为有效观测。 */
            uint8_t types_ok=1;
            for(unsigned i=0;i<vision->count;i++)
                if(vision->targets[i].type>COMM_TYPE_MAX) {types_ok=0;break;}
            if(types_ok) pose_pending=1;
        }
    }
    /* 如果本轮还没执行Pose_Step，这里先记NO_POSE但不丢弃帧；
     * 下一轮Pose_Step处理同一帧后，World_Step用同一generation重试发布。 */
    if(pose_pending && vision && vision->generation==world.generation) {
        if(!Pose_VisionReference(vision,&world.reference)) {
            world.status=WORLD_NO_POSE;
        } else {
            publish_snapshot(vision);
            pose_pending=0;
        }
    }
    /* 无符号相减适配HAL tick回绕；故障和缺位姿不伪装成正常空帧。 */
    if(world.status==WORLD_READY && now_ms-world.rx_ms>=WORLD_STALE_MS)
        world.status=WORLD_STALE;
}
const WorldSnapshot *World_Get(void) { return &world; }

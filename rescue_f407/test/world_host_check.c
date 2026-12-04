/* 独立断言：坐标基向量、往返换算、帧生命周期与真实定位链。 */
#include "world.h"
#include "board_imu.h"
#include "motion.h"
#include "enclosure.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define PI 3.14159265358979323846f
static BoardImuSample sample;
static unsigned pending;
static float left, right;
void BoardWheels_Set(float l,float r) { left=l;right=r; }
void BoardWheels_Enable(uint8_t v) {(void)v;}
uint8_t BoardWheels_Enabled(void) {return 1;}
uint8_t BoardWheels_EnableFailed(void) {return 0;}
bool Enclosure_Request(uint8_t target,uint32_t ms) {(void)target;(void)ms;return true;}
Enclosure_State Enclosure_GetState(void) {return ENCLOSURE_UP;}
uint8_t BoardImu_Take(BoardImuSample *out) {
    if (!pending) return 0;
    pending=0; *out=sample; return 1;
}
uint8_t BoardWheels_Feedback(float d[2], uint32_t ms[2]) {(void)d;(void)ms;return 0;}
static void near(float a,float b) {assert(fabsf(a-b)<0.02f);}
static void step(uint32_t ms, CommVisionFrame *f) {
    sample=(BoardImuSample){{0,0,16384},{0,0,0},ms}; pending=1;
    Pose_Step(ms,1,0,f); World_Step(ms,f);
}
static void init(Pose p,Pose zones[2]) {
    Pose_Init(p,zones); World_Init(zones);
    for(uint32_t ms=10;ms<=3030;ms+=10) step(ms,0);
    assert(Pose_Calibrated());
}
int main(void) {
    const float ex[4]={100,-20,-100,20}, ey[4]={20,100,-20,-100};
    for(unsigned i=0;i<4;i++) {
        Pose ref={300,-500,i*PI/2};
        Pose body={100,20,PI/2};
        Pose field=World_BodyToField(ref,body);
        near(field.x_mm,300+ex[i]);near(field.y_mm,-500+ey[i]);
        near(remainderf(field.theta_rad-ref.theta_rad,2*PI),PI/2);
        Pose back=World_FieldToBody(ref,field);
        near(back.x_mm,100);near(back.y_mm,20);near(back.theta_rad,PI/2);
    }
    /* 任意角度/负坐标，验证逆变换，不局限于轴对齐。 */
    for(int i=-180;i<=180;i++) {
        Pose ref={-900,700,i*PI/180}, body={-32768,32767,-2.7f};
        Pose back=World_FieldToBody(ref,World_BodyToField(ref,body));
        near(back.x_mm,body.x_mm);near(back.y_mm,body.y_mm);near(back.theta_rad,body.theta_rad);
    }
    Pose zones[2]={{-150,1350,PI/2},{150,1350,PI/2}};
    init((Pose){300,-500,PI/2},zones);
    assert(World_Get()->status==WORLD_NO_FRAME);
    CommVisionFrame f; memset(&f,0,sizeof f);f.generation=1;f.rx_ms=3040;f.count=4;
    f.targets[0]=(CommVisionTarget){0,100,20,9000};
    f.targets[1]=(CommVisionTarget){3,-100,-20,-18000};
    f.targets[2]=(CommVisionTarget){4,1000,0,0};
    f.targets[3]=(CommVisionTarget){5,1200,0,0};
    step(3040,&f);
    const WorldSnapshot *w=World_Get();
    assert(w->status==WORLD_READY && w->block_count==2 && w->zone_count==2);
    near(w->blocks[0].body.theta_rad,0);
    near(w->blocks[0].field.x_mm,World_BodyToField(Pose_Get(),w->blocks[0].body).x_mm);
    near(w->reference.x_mm,Pose_Get().x_mm); /* 同帧纠偏后参考必须一致。 */
    near(w->own_zones[0].y_mm,1350);assert(w->zones[1].type==5);
    Pose saved=w->blocks[0].field;
    Pose_OpeningDistance(200);World_Step(3050,&f);
    near(w->blocks[0].field.x_mm,saved.x_mm);near(w->blocks[0].field.y_mm,saved.y_mm);
    World_Step(3540,&f);assert(w->status==WORLD_STALE);
    f.generation++;f.rx_ms=3550;f.count=0;step(3550,&f);
    assert(w->status==WORLD_READY && !w->block_count && !w->zone_count);
    f.generation++;f.rx_ms=3560;f.count=0xFF;step(3560,&f);
    assert(w->status==WORLD_FAULT && !w->block_count);
    f.generation++;f.rx_ms=3570;f.count=COMM_MAX_TARGETS;
    for(unsigned i=0;i<f.count;i++) f.targets[i]=(CommVisionTarget){2,100,0,32767};
    step(3570,&f);assert(w->block_count==COMM_MAX_TARGETS);
    near(w->blocks[0].body.theta_rad,0);
    f.generation++;f.rx_ms=3580;f.targets[31].type=8;step(3580,&f);
    assert(w->status==WORLD_FAULT && !w->block_count);
    f.generation++;f.rx_ms=3590;f.count=33;step(3590,&f);
    assert(w->status==WORLD_FAULT);
    /* 有帧但没有时刻对应的定位，不能伪造场地目标。 */
    Pose_Init((Pose){0,0,0},zones);World_Init(zones);
    f.generation=1;f.rx_ms=1;f.count=1;f.targets[0].type=0;
    World_Step(1,&f);assert(w->status==WORLD_NO_POSE);
    /* uint32 tick跨零，帧号从最大值绕回0仍为新帧。 */
    init((Pose){0,0,0},zones);
    f.generation=UINT32_MAX;f.rx_ms=UINT32_MAX-100;f.count=0;
    step(UINT32_MAX-100,&f);assert(w->status==WORLD_READY);
    World_Step(398,&f);assert(w->status==WORLD_READY);
    World_Step(399,&f);assert(w->status==WORLD_STALE);
    f.generation=0;f.rx_ms=410;step(410,&f);assert(w->status==WORLD_READY);
    /* 真实world→motion：车头四向时，车体正前方目标都应产生正向等轮速。 */
    for(unsigned i=0;i<4;i++) {
        init((Pose){300,-500,i*PI/2},zones);
        f.generation=1;f.rx_ms=3040;f.count=1;
        f.targets[0]=(CommVisionTarget){0,200,0,0};step(3040,&f);
        Motion_Init();
        Motion_Point(w->blocks[0].field.x_mm,w->blocks[0].field.y_mm,100,3040);
        Motion_Tick(3040);assert(left>0 && right>0);near(left,right);
        /* 左侧目标应逆时针，差速右轮快于左轮；正后方允许任一180度方向。 */
        f.generation++;f.rx_ms=3060;f.targets[0].x_mm=0;f.targets[0].y_mm=200;
        step(3060,&f);
        Motion_Point(w->blocks[0].field.x_mm,w->blocks[0].field.y_mm,100,3060);
        Motion_Tick(3060);assert(right>left);
        Motion_Turn(remainderf(w->blocks[0].field.theta_rad+PI/2-Pose_Get().theta_rad,2*PI),1,3080);
        Motion_Tick(3080);assert(right>left);
    }
    /* 延迟处理：参考取发布时刻，而非处理时刻已经前进的车姿。 */
    init((Pose){0,0,0},zones);
    step(3040,0);Pose_OpeningDistance(200);
    f.generation=1;f.rx_ms=3040;f.count=1;f.targets[0]=(CommVisionTarget){0,100,0,0};
    step(3060,&f);near(w->reference.x_mm,0);near(w->blocks[0].field.x_mm,100);
    near(Pose_Get().x_mm,200);
    /* 调用顺序容错：先World_Step后Pose_Step时，同一帧要能在下一轮补发布。 */
    init((Pose){0,0,0},zones);
    memset(&f,0,sizeof f);
    f.generation=1;f.rx_ms=3040;f.count=1;
    f.targets[0]=(CommVisionTarget){0,100,0,0};
    World_Step(3040,&f);
    assert(w->status==WORLD_NO_POSE);
    step(3040,&f);
    assert(w->status==WORLD_READY && w->block_count==1);
    /* 地标纠偏只改写不早于该帧发布时刻的历史。 */
    init((Pose){0,0,0},zones);
    step(3040,0);
    Pose old=Pose_Get();
    memset(&f,0,sizeof f);
    f.generation=1;f.rx_ms=3060;f.count=1;
    f.targets[0]=(CommVisionTarget){4,100,0,0};
    step(3060,&f);
    assert(fabsf(Pose_Get().x_mm-old.x_mm)>1.0f);
    f.generation=2;f.rx_ms=3040;f.count=1;
    f.targets[0]=(CommVisionTarget){0,100,0,0};
    step(3080,&f);
    near(w->reference.x_mm,old.x_mm);
    near(w->reference.y_mm,old.y_mm);
    near(w->reference.theta_rad,old.theta_rad);
    /* 全int16边界地标距离平方不能溢出；近地标优先，不误选远地标。 */
    init((Pose){0,0,0},zones);
    f.generation=1;f.rx_ms=3040;f.count=2;
    f.targets[0]=(CommVisionTarget){4,-32768,-32768,0};
    f.targets[1]=(CommVisionTarget){5,100,0,9000};
    step(3040,&f);near(Pose_Get().x_mm,10);near(Pose_Get().y_mm,30);
    near(Pose_Get().theta_rad,0);
    Pose lower[2]={{150,-1350,-PI/2},{-150,-1350,-PI/2}}, copied[2];
    init((Pose){0,0,0},lower);Pose_GetOwnZones(copied);
    near(copied[0].theta_rad,-PI/2);near(World_Get()->own_zones[1].y_mm,-1350);
    puts("world checks passed: transforms, units, pose correction, lifecycle, capacity, wrap");
    return 0;
}

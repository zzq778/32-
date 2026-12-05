/* 真实编码器/IMU推进定位；发布时刻与处理时刻分离及历史淘汰测试。 */
#include "world.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define PI 3.14159265358979323846f
static BoardImuSample imu;
static uint8_t pending,wheel_ready;
static float degrees[2];
static uint32_t wheel_ms;
uint8_t BoardImu_Take(BoardImuSample *s){if(!pending)return 0;pending=0;*s=imu;return 1;}
uint8_t BoardWheels_Feedback(float d[2],uint32_t ms[2]) {
 if(!wheel_ready)return 0;
 d[0]=degrees[0];d[1]=degrees[1];ms[0]=ms[1]=wheel_ms;return 1;
}
static void tick(uint32_t now,int16_t gyro,CommVisionFrame *f) {
 imu=(BoardImuSample){{0,0,16384},{0,0,gyro},now};pending=1;
 Pose_Step(now,1,0,f);World_Step(now,f);
}
static void close_to(float actual,float expected) {assert(fabsf(actual-expected)<0.01f);}
static void init(uint32_t start) {
 Pose zones[2]={{-150,1350,PI/2},{150,1350,PI/2}};
 wheel_ready=0;degrees[0]=degrees[1]=0;
 Pose_Init((Pose){0,0,0},zones);World_Init(zones);
 for(uint32_t dt=0;dt<=3020;dt+=10)tick(start+dt,0,0);
 assert(Pose_Calibrated());
}
int main(void) {
 init(10);
 CommVisionFrame f;memset(&f,0,sizeof f);
 Pose ref;
 assert(!Pose_VisionReference(0,&ref));assert(!Pose_VisionReference(&f,0));
 wheel_ready=1;wheel_ms=3040;tick(3040,0,0);
 wheel_ms=3060;tick(3060,0,0); /* 第二组轮反馈建立配对基准。 */
 wheel_ms=3080;degrees[0]=36;degrees[1]=-36;
 f.generation=1;f.rx_ms=3060;f.count=1;f.targets[0]=(CommVisionTarget){0,1000,0,0};
 tick(3080,0,&f);
 float moved=65*PI/10;
 close_to(Pose_Get().x_mm,moved);
 close_to(World_Get()->reference.x_mm,0);
 close_to(World_Get()->blocks[0].field.x_mm,1000);
 assert(Pose_VisionReference(&f,&ref));
 CommVisionFrame mismatch=f;mismatch.rx_ms++;
 assert(!Pose_VisionReference(&mismatch,&ref));
 mismatch=f;mismatch.generation++;
 assert(!Pose_VisionReference(&mismatch,&ref));
 /* 同一帧跨多轮运动也不重投影；下一新帧才替换参考。 */
 for(uint32_t ms=3100;ms<=3180;ms+=20) {
  wheel_ms=ms;degrees[0]+=36;degrees[1]-=36;tick(ms,0,&f);
  close_to(World_Get()->blocks[0].field.x_mm,1000);
 }
 f.generation++;f.rx_ms=3200;f.targets[0].x_mm=500;
 wheel_ms=3200;tick(3200,0,&f);
 close_to(World_Get()->blocks[0].field.x_mm,Pose_Get().x_mm+500);
 /* 多于32轮后旧时刻不再有历史，应报告NO_POSE而非偷偷用当前姿态。 */
 for(uint32_t ms=3220;ms<=3900;ms+=20)tick(ms,0,0);
 f.generation++;f.rx_ms=3200;tick(3920,0,&f);
 assert(World_Get()->status==WORLD_NO_POSE && !Pose_VisionReference(&f,&ref));
 /* 下一有效帧恢复，无效状态不粘住；重复帧不重复吸收地标纠偏。 */
 f.generation++;f.rx_ms=3940;f.targets[0]=(CommVisionTarget){4,100,0,9000};tick(3940,0,&f);
 assert(World_Get()->status==WORLD_READY);
 Pose corrected=Pose_Get();
 for(uint32_t ms=3960;ms<=4100;ms+=20)tick(ms,0,&f);
 close_to(Pose_Get().x_mm,corrected.x_mm);close_to(Pose_Get().y_mm,corrected.y_mm);
 /* 实际陀螺仪正转：field投影应位于车头左侧，不交换x/y或正负。 */
 init(10);
 for(uint32_t ms=3040;ms<=3540;ms+=20)tick(ms,11790,0);
 assert(Pose_Get().theta_rad>0.7f && Pose_Get().theta_rad<0.9f);
 f.generation=1;f.rx_ms=3560;f.targets[0]=(CommVisionTarget){0,100,0,0};tick(3560,0,&f);
 assert(World_Get()->blocks[0].field.x_mm>60 && World_Get()->blocks[0].field.y_mm>60);
 /* 校准、历史保存和查找实际跨tick零点，包含rx_ms=0有效帧。 */
 init(UINT32_MAX-3019);
 f.generation=1;f.rx_ms=20;tick(20,0,&f);
 assert(World_Get()->status==WORLD_READY);
 init(UINT32_MAX-3039);
 f.generation=1;f.rx_ms=0;tick(0,0,&f);
 assert(World_Get()->status==WORLD_READY);
 /* 轮反馈跨tick回绕后仍须连续积分，而不是等待计数追上旧时间戳。 */
 init(UINT32_MAX-3100U);
 wheel_ready=1;wheel_ms=UINT32_MAX-60U;tick(wheel_ms,0,0);
 wheel_ms=UINT32_MAX-40U;tick(wheel_ms,0,0);
 degrees[0]=36;degrees[1]=-36;wheel_ms=UINT32_MAX-20U;tick(wheel_ms,0,0);
 float before_wrap=Pose_Get().x_mm;
 degrees[0]=72;degrees[1]=-72;wheel_ms=10U;tick(wheel_ms,0,0);
 close_to(Pose_Get().x_mm-before_wrap,65*PI/10);
 puts("timing passed: wheel motion, delayed vision, identity, eviction, recovery, gyro, tick-zero");
 return 0;
}

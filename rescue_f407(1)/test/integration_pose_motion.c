/* 主机联测：IMU/编码器/视觉 -> Pose -> Motion -> 轮速；不模拟 HAL。 */
#include "pose.h"
#include "motion.h"
#include "board_imu.h"
#include "board_wheels.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI 3.14159265358979323846f
static BoardImuSample imu;
static uint8_t imu_new, enabled;
static float commanded[2], wheel_deg[2];
static uint32_t wheel_ms[2];
static CommVisionFrame vision;
uint8_t BoardImu_Take(BoardImuSample *s) { if (!imu_new) return 0; *s=imu; imu_new=0; return 1; }
uint8_t BoardWheels_Feedback(float d[2],uint32_t ms[2])
{ if (!wheel_ms[0]||!wheel_ms[1]) return 0; for(int i=0;i<2;i++){d[i]=wheel_deg[i];ms[i]=wheel_ms[i];}return 1; }
void BoardWheels_Set(float l,float r){commanded[0]=l;commanded[1]=r;}
void BoardWheels_Enable(uint8_t v){enabled=v;}
uint8_t BoardWheels_Enabled(void){return enabled;}
uint8_t BoardWheels_EnableFailed(void){return 0;}
bool Enclosure_Request(uint8_t t,uint32_t ms){(void)t;(void)ms;return true;}
Enclosure_State Enclosure_GetState(void){return ENCLOSURE_UP;}
static void tick(uint32_t ms,int16_t gz,uint8_t still,uint8_t bumps)
{
 imu=(BoardImuSample){{0,0,16384},{0,0,gz},ms};imu_new=1;
 Pose_Step(ms,still,bumps,&vision);Motion_Tick(ms);
}
int main(void)
{
 Pose zones[2]={{1000,0,0},{0,1000,0}};
 Pose_Init((Pose){0,0,0},zones);Motion_Init();
 /* 静止三秒标定后，过带时轮角随意跳变，不能变成里程。 */
 for(uint32_t ms=100;ms<=3200;ms+=20)tick(ms,0,1,0);
 assert(Pose_Calibrated());
 for(uint32_t ms=3220;ms<=7200;ms+=20){wheel_deg[0]+=10;wheel_deg[1]-=10;wheel_ms[0]=ms;wheel_ms[1]=ms;tick(ms,0,0,1);}
 assert(fabsf(Pose_Get().x_mm)<0.01f);
 Pose_OpeningDistance(800);
 assert(fabsf(Pose_Get().x_mm-800)<0.01f);
 /* 过带后的第一份轮反馈重记基准，不把颠簸的累计角算进来。 */
 wheel_deg[0]+=100;wheel_deg[1]-=100;wheel_ms[0]=7220;wheel_ms[1]=7220;tick(7220,0,0,0);
 assert(fabsf(Pose_Get().x_mm-800)<0.01f);
 /* 之后才按实际车轮反馈推进平面坐标。 */
 wheel_deg[0]+=36;wheel_deg[1]-=36;wheel_ms[0]=7240;wheel_ms[1]=7240;tick(7240,0,0,0);
 assert(Pose_Get().x_mm>815 && Pose_Get().x_mm<825);
 /* 减速带后的陀螺仪航向接入动作闭环，带±π折返完成右转90度。 */
 Motion_Turn(-PI/2,-1.2f,7260);
 for(uint32_t ms=7260;ms<13000 && Motion_GetResult()==MOTION_RUNNING;ms+=20){
   float omega=(commanded[1]-commanded[0])/173.94f;
   tick(ms,(int16_t)lrintf(omega*BOARD_IMU_GYRO_LSB_PER_DPS*180.0f/PI),0,0);
 }
 assert(Motion_GetResult()==MOTION_DONE);
 assert(fabsf(remainderf(Pose_Get().theta_rad+PI/2,2*PI))<0.06f);
 assert(commanded[0]==0 && commanded[1]==0);
 /* 安置区新帧只修正一次；帧消失后不再次拖动当前位置。 */
 vision.count=1;vision.generation=1;vision.rx_ms=13020;
 vision.targets[0]=(CommVisionTarget){4,100,0,0};
 tick(13020,0,0,0);
 Pose corrected=Pose_Get();
 tick(13040,0,0,0);assert(fabsf(Pose_Get().x_mm-corrected.x_mm)<0.001f);
 vision.count=0;vision.generation=2;tick(13060,0,0,0);
 assert(fabsf(Pose_Get().x_mm-corrected.x_mm)<0.001f);
 puts("pose-motion integration passed: calibration, bump, reset, wheel, gyro turn, zone");
 return 0;
}

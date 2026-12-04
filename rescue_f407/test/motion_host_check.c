/* 主机测试：gcc -I Core/motion -I Core/pose -I Core/comm -I Board -I Hardware/servo
 * Core/motion/motion.c test/motion_host_check.c -lm -o /tmp/motion_check && /tmp/motion_check
 * 模拟定位和驱动接口，不进入板上 BUILD_TESTS。 */
#include "motion.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
static Pose pose;
static float left,right;
static uint8_t enabled,failed;
static Enclosure_State enclosure=ENCLOSURE_UP;
Pose Pose_Get(void){return pose;}
void BoardWheels_Set(float l,float r){left=l;right=r;}
void BoardWheels_Enable(uint8_t value){(void)value;}
uint8_t BoardWheels_Enabled(void){return enabled;}
uint8_t BoardWheels_EnableFailed(void){return failed;}
bool Enclosure_Request(uint8_t target,uint32_t now){(void)now;enclosure=ENCLOSURE_MOVING;(void)target;return true;}
Enclosure_State Enclosure_GetState(void){return enclosure;}
int main(void){
 Motion_Init(); Motion_Timed(200,100); Motion_Tick(500);
 assert(Motion_GetResult()==MOTION_RUNNING); enabled=1; Motion_Tick(500);
 Motion_Tick(599); assert(Motion_GetResult()==MOTION_RUNNING);
 Motion_Tick(600); assert(Motion_GetResult()==MOTION_DONE && left==0 && right==0);
 Motion_Distance(100,100,1000); Motion_Tick(1000); assert(Motion_GetResult()==MOTION_RUNNING);
 pose.x_mm=95; Motion_Tick(1020);assert(Motion_GetResult()==MOTION_DONE);
 pose=(Pose){0};Motion_Turn(6.2831853f,2,2000);
 for(int i=1;i<=31;i++){pose.theta_rad=i*0.2f; if(pose.theta_rad>3.14159265f)pose.theta_rad-=6.2831853f;Motion_Tick(2000+i*100);}
 assert(Motion_GetResult()==MOTION_RUNNING);pose.theta_rad=0;Motion_Tick(5200);
 assert(Motion_GetResult()==MOTION_DONE);
 pose=(Pose){0}; Motion_Point(100,0,100,6000);pose.x_mm=100;Motion_Tick(6020);
 assert(Motion_GetResult()==MOTION_DONE);
 pose.x_mm=0;Motion_Point(100,0,100,7000);Motion_Tick(7000);Motion_Tick(17000);
 assert(Motion_GetResult()==MOTION_BLOCKED);
 Motion_Distance(500,100,12500);
 Motion_Turn(1,1,12500); /* 新命令替换旧的定距动作。 */
 assert(Motion_GetResult()==MOTION_RUNNING);
 Motion_Stop();assert(Motion_GetResult()==MOTION_IDLE);
 Motion_Enclosure(ENCLOSURE_DOWN,13000);Motion_Tick(13000);assert(Motion_GetResult()==MOTION_RUNNING);
 enclosure=ENCLOSURE_DOWN;Motion_Tick(15500);assert(Motion_GetResult()==MOTION_DONE);
 enabled=0;failed=1;Motion_Timed(100,100);Motion_Tick(16020);
 assert(Motion_GetResult()==MOTION_BLOCKED);
 Motion_Stop();assert(Motion_GetResult()==MOTION_IDLE);return 0;
}

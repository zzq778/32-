/* 运动状态机闭环模拟：车体按输出轮速理想运动，每20ms更新一次位姿。 */
#include "motion.h"
#include "enclosure.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static Pose body;
static float left,right, actual_left, actual_right;
Pose Pose_Get(void){return body;}
void BoardWheels_Set(float l,float r){left=l;right=r;}
void BoardWheels_Enable(uint8_t on){(void)on;}
uint8_t BoardWheels_Enabled(void){return 1;}
uint8_t BoardWheels_EnableFailed(void){return 0;}
bool Enclosure_Request(uint8_t target,uint32_t now){(void)target;(void)now;return true;}
Enclosure_State Enclosure_GetState(void){return ENCLOSURE_UP;}
static void turn_case(float initial,float radians,float rate,float response,float grip)
{
    Motion_Init();body=(Pose){0,0,initial};actual_left=actual_right=0;
    Motion_Turn(radians,rate,1000);
    for(uint32_t ms=1000;ms<25000;ms+=20){
        Motion_Tick(ms);
        /* response模拟电机轮速跟随，grip模拟过带后轮胎打滑。 */
        actual_left+=(left-actual_left)*response;
        actual_right+=(right-actual_right)*response;
        body.theta_rad=remainderf(body.theta_rad + (actual_right-actual_left)
                                  *grip/173.94f*0.02f,6.2831853f);
        if(Motion_GetResult()!=MOTION_RUNNING)break;
    }
    if(Motion_GetResult()!=MOTION_DONE)
        fprintf(stderr,"turn failed: start=%.2f rad=%.2f rate=%.2f response=%.2f grip=%.2f result=%d\n",initial,radians,rate,response,grip,Motion_GetResult());
    assert(Motion_GetResult()==MOTION_DONE);
}
int main(void)
{
 for(unsigned i=0;i<8;i++){
  float start=-3.14159265f+i*0.78539816f;
  turn_case(start,1.57079633f,2.0f,1.0f,1.0f);
  turn_case(start,-1.57079633f,2.0f,0.2f,0.8f);
  turn_case(start,6.2831853f,2.0f,0.2f,0.8f);
  turn_case(start,-6.2831853f,1.2f,0.2f,0.8f);
  turn_case(start,-6.2831853f,-1.2f,0.2f,0.8f);
 }
 /* 没有位姿更新时，超时应报告受阻，不能错误地报告转向完成。 */
 Motion_Init();body=(Pose){0};Motion_Turn(1.57079633f,2.0f,30000);
 for(uint32_t ms=30000;ms<35000;ms+=20)Motion_Tick(ms);
 assert(Motion_GetResult()==MOTION_BLOCKED);
 puts("40 turn dynamics cases and one frozen-heading case passed");
 return 0;
}

/* 独立double参考、穷举协议角度及随机帧序列。固定种子保证可复现。 */
#include "world.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define DPI 3.14159265358979323846
static uint32_t seed=0x4072026;
static BoardImuSample sample;
static unsigned pending;
uint8_t BoardImu_Take(BoardImuSample *out) {
 if(!pending)return 0;
 pending=0;*out=sample;return 1;
}
uint8_t BoardWheels_Feedback(float d[2],uint32_t ms[2]) {(void)d;(void)ms;return 0;}
static uint32_t random32(void) {seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static float random_mm(void) {return (float)((int32_t)(random32()%65536)-32768);}
static void close_to(double actual,double expected,double tolerance) {
 if(!(fabs(actual-expected)<tolerance)) {
  fprintf(stderr,"actual %.12g expected %.12g tolerance %.12g seed %u\n",actual,expected,tolerance,seed);
  assert(0);
 }
}
static void verify(Pose ref,Pose body,Pose field) {
 double a=ref.theta_rad,c=cos(a),s=sin(a);
 close_to(field.x_mm,ref.x_mm+c*body.x_mm-s*body.y_mm,0.025);
 close_to(field.y_mm,ref.y_mm+s*body.x_mm+c*body.y_mm,0.025);
 close_to(remainder((double)field.theta_rad-ref.theta_rad-body.theta_rad,2*DPI),0,0.000003);
 Pose back=World_FieldToBody(ref,field);
 close_to(back.x_mm,body.x_mm,0.035);close_to(back.y_mm,body.y_mm,0.035);
 close_to(remainder((double)back.theta_rad-body.theta_rad,2*DPI),0,0.000003);
}
static void step(uint32_t ms,CommVisionFrame *f) {
 sample=(BoardImuSample){{0,0,16384},{0,0,0},ms};pending=1;
 Pose_Step(ms,1,0,f);World_Step(ms,f);
}
int main(void) {
 for(unsigned i=0;i<100000;i++) {
  Pose ref={random_mm(),random_mm(),(float)((int32_t)(random32()%628319)-314159)*0.00001f};
  Pose body={random_mm(),random_mm(),(float)((int32_t)(random32()%628319)-314159)*0.00001f};
  verify(ref,body,World_BodyToField(ref,body));
 }
 Pose zones[2]={{-150,1350,(float)(DPI/2)},{150,1350,(float)(DPI/2)}};
 Pose_Init((Pose){300,-500,(float)(DPI/3)},zones);World_Init(zones);
 for(uint32_t ms=10;ms<=3030;ms+=10)step(ms,0);
 CommVisionFrame f;memset(&f,0,sizeof f);
 uint32_t ms=3040;
 for(int yaw=-32768;yaw<=32767;yaw++,ms++) {
  f.generation++;f.rx_ms=ms;f.count=1;
  f.targets[0]=(CommVisionTarget){0,-32768,32767,(int16_t)yaw};step(ms,&f);
  const WorldSnapshot *w=World_Get();assert(w->status==WORLD_READY);
  close_to(w->blocks[0].body.theta_rad,0,0.000002);
  verify(w->reference,w->blocks[0].body,w->blocks[0].field);
 }
 /* 全部count字节及type字节，不允许半帧发布或超容量访问。 */
 for(unsigned count=0;count<256;count++,ms++) {
  f.generation++;f.rx_ms=ms;f.count=(uint8_t)count;
  for(unsigned j=0;j<COMM_MAX_TARGETS;j++)f.targets[j]=(CommVisionTarget){0,0,0,0};
  step(ms,&f);const WorldSnapshot *w=World_Get();
  assert(w->status==(count<=32?WORLD_READY:WORLD_FAULT));
  assert(w->block_count==(count<=32?count:0) && w->zone_count==0);
 }
 for(unsigned type=0;type<256;type++,ms++) {
  f.generation++;f.rx_ms=ms;f.count=32;
  for(unsigned j=0;j<32;j++)f.targets[j]=(CommVisionTarget){(uint8_t)type,100,0,0};
  step(ms,&f);const WorldSnapshot *w=World_Get();
  assert(w->status==(type<=5?WORLD_READY:WORLD_FAULT));
  assert(w->block_count==(type<=3?32:0));assert(w->zone_count==(type>=4 && type<=5?32:0));
 }
 for(unsigned i=0;i<20000;i++,ms+=10) {
  f.generation++;f.rx_ms=ms;f.count=(uint8_t)(random32()%33);
  unsigned blocks=0,z=0;
  for(unsigned j=0;j<f.count;j++) {
   uint8_t type=(uint8_t)(random32()%(COMM_TYPE_MAX+1U));
   f.targets[j]=(CommVisionTarget){type,(int16_t)random_mm(),(int16_t)random_mm(),(int16_t)random_mm()};
   if(type<=3)blocks++;else z++;
  }
  step(ms,&f);const WorldSnapshot *w=World_Get();
  assert(w->status==WORLD_READY && w->block_count==blocks && w->zone_count==z);
  Pose current=Pose_Get();close_to(w->reference.x_mm,current.x_mm,0.001);
  close_to(w->reference.y_mm,current.y_mm,0.001);
  close_to(w->reference.theta_rad,current.theta_rad,0.00001);
  unsigned bi=0,zi=0;
  for(unsigned j=0;j<f.count;j++) {
   const CommVisionTarget *in=&f.targets[j];
   const WorldTarget *out=in->type<=3?&w->blocks[bi++]:&w->zones[zi++];
   assert(out->type==in->type && out->body.x_mm==in->x_mm && out->body.y_mm==in->y_mm);
   verify(w->reference,out->body,out->field);
  }
  WorldSnapshot saved=*w;
  World_Step(ms+499,0);assert(w->status==WORLD_READY);
  assert(memcmp(&saved,w,sizeof saved)==0);
  World_Step(ms+500,0);assert(w->status==WORLD_STALE);
 }
 puts("stress passed: 100000 double oracles, 65536 yaw values, 256 counts/types, 20000 frame sequences");
 return 0;
}

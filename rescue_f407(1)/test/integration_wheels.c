/* 主机联测：轮速接口与电机总线的命令顺序、方向和反馈。 */
#include "board_wheels.h"
#include "board_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint8_t tx[32],reply[32],pending,received,cmd,injected_error;
static uint16_t tx_len,reply_len;
static uint32_t last_ms;
void BoardMotor_Init(void){pending=received=0;}
uint8_t BoardMotor_Start(const uint8_t *p,uint16_t n,uint16_t r)
{memcpy(tx,p,n);tx_len=n;reply_len=r;cmd=p[1];pending=1;received=0;return 1;}
uint8_t BoardMotor_StartBroadcast(const uint8_t *p,uint16_t n,uint16_t r)
{memcpy(tx,p,n);tx_len=n;reply_len=r;cmd=p[1];pending=1;received=0;return 1;}
uint8_t BoardMotor_IsBusy(void){return 0;}
void BoardMotor_Cancel(void){pending=received=0;}
uint8_t BoardMotor_TakeError(void)
{uint8_t e=injected_error;injected_error=0;return e;}
uint32_t BoardMotor_LastRxTick(void){return last_ms;}
uint8_t BoardMotor_Poll(uint8_t *p,uint16_t cap,uint16_t *n)
{if(!pending||!received)return 0;assert(cap>=reply_len);memcpy(p,reply,reply_len);*n=reply_len;pending=received=0;return 1;}
static void ack(uint32_t ms,uint8_t address,uint8_t function,uint8_t sign,uint32_t raw)
{last_ms=ms;received=1;reply[0]=address;reply[1]=function;reply[2]=sign;
 reply[3]=(uint8_t)(raw>>24);reply[4]=(uint8_t)(raw>>16);
 reply[5]=(uint8_t)(raw>>8);reply[6]=(uint8_t)raw;reply[7]=0x6b;}
int main(void)
{
 BoardWheels_Init();BoardWheels_Enable(1);BoardWheels_Tick(1);
 /* 先显式停止，再使能；零目标不发 F6 0 RPM。 */
 assert(cmd==0xfe && tx_len==10 && reply_len==4);
 ack(2,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(2);
 BoardWheels_Tick(3);
 assert(cmd==0xf3 && tx_len==6 && reply_len==4 && tx[0]==1 && tx[3]==1);
 ack(3,1,0xf3,2,0);reply[3]=0x6b;BoardWheels_Tick(3);
 /* 右轮单独使能，必须等地址2回包后才能算两轮都使能。 */
 BoardWheels_Tick(4);
 assert(cmd==0xf3 && tx_len==6 && reply_len==4 && tx[0]==2);
 ack(4,2,0xf3,2,0);reply[3]=0x6b;BoardWheels_Tick(4);
 assert(BoardWheels_Enabled() && !BoardWheels_EnableFailed());
 BoardWheels_Set(-173.94f,173.94f);BoardWheels_Tick(5);
 assert(cmd==0xf6 && tx_len==16 && tx[0]==1 && tx[8]==2);
 assert(tx[2]==1 && tx[10]==1); /* 左后退、右物理反装，转向时两电机方向位相同。 */
 assert(tx[3]==0 && tx[4]>0 && tx[11]==0 && tx[12]>0);
 ack(6,1,0xf6,2,0);reply[3]=0x6b;BoardWheels_Tick(6);
 BoardWheels_Tick(25);assert(cmd==0x36 && tx[0]==1);
 ack(26,1,0x36,0,65536);BoardWheels_Tick(26);
 BoardWheels_Tick(47);assert(cmd==0x36 && tx[0]==2);
 ack(48,2,0x36,1,65536);BoardWheels_Tick(48);
 float d[2];uint32_t t[2];assert(BoardWheels_Feedback(d,t));
 assert(fabsf(d[0]-360)<0.01f && fabsf(d[1]+360)<0.01f);
 assert(t[0]==26 && t[1]==48);

 /* 单轮零目标：先只停左轮，再单发右轮速度；不广播 F6 0 RPM。 */
 BoardWheels_Set(0,173.94f);BoardWheels_Tick(49);
 assert(cmd==0xfe && tx_len==5 && reply_len==4 && tx[0]==1);
 ack(50,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(50);
 BoardWheels_Tick(51);
 assert(cmd==0xf6 && tx_len==8 && reply_len==4 && tx[0]==2);
 assert(tx[2]==1 && tx[3]==0 && tx[4]>0);
 ack(52,2,0xf6,2,0);reply[3]=0x6b;BoardWheels_Tick(52);

 /* 反向：只停右轮，再单发左轮速度。 */
 BoardWheels_Set(173.94f,0);BoardWheels_Tick(53);
 assert(cmd==0xfe && tx_len==5 && reply_len==4 && tx[0]==2);
 ack(54,2,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(54);
 BoardWheels_Tick(55);
 assert(cmd==0xf6 && tx_len==8 && reply_len==4 && tx[0]==1);
 assert(tx[2]==0 && tx[3]==0 && tx[4]>0);
 ack(56,1,0xf6,2,0);reply[3]=0x6b;BoardWheels_Tick(56);

 /* 两轮都零仍可用一次广播停止收口。 */
 BoardWheels_Set(0,0);BoardWheels_Tick(57);
 assert(cmd==0xfe && tx_len==10 && reply_len==4);
 ack(58,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(58);

 /* 右轮使能回包无效时必须报失败，不能只凭左轮回包认为两轮都好了。 */
 BoardWheels_Init();BoardWheels_Enable(1);BoardWheels_Tick(101);
 ack(102,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(102);
 BoardWheels_Tick(103);
 ack(103,1,0xf3,2,0);reply[3]=0x6b;BoardWheels_Tick(103);
 BoardWheels_Tick(104);
 ack(104,2,0xf3,0,0);reply[3]=0x6b;BoardWheels_Tick(104);
 assert(!BoardWheels_Enabled() && BoardWheels_EnableFailed());
 BoardWheels_Tick(105);
 assert(cmd==0xfe && tx_len==10 && reply_len==4);

 /* USART2 错误：等待中的使能事务必须结束，回到显式停止，不卡在 waiting。 */
 BoardWheels_Init();BoardWheels_Enable(1);BoardWheels_Tick(201);
 assert(cmd==0xfe && tx_len==10 && reply_len==4);
 ack(202,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(202);
 BoardWheels_Tick(203);
 assert(cmd==0xf3 && tx_len==6 && reply_len==4 && tx[0]==1);
 injected_error=1;
 BoardWheels_Tick(204);
 assert(!BoardWheels_Enabled() && BoardWheels_EnableFailed());
 BoardWheels_Tick(205);
 assert(cmd==0xfe && tx_len==10 && reply_len==4);

 /* 停止回包连续超时：有界补发两次，之后继续主循环。 */
 BoardWheels_Init();BoardWheels_Tick(301);
 assert(cmd==0xfe && tx_len==10);
 BoardWheels_Tick(321);BoardWheels_Tick(322);
 assert(cmd==0xfe && tx_len==10);
 BoardWheels_Tick(342);BoardWheels_Tick(343);
 assert(cmd==0xfe && tx_len==10);
 BoardWheels_Tick(363);BoardWheels_Tick(364);
 assert(cmd==0x36 && tx[0]==1 && tx_len==3);

 /* 速度回包连续超时：同一目标有界补发两次，之后继续轮询。 */
 BoardWheels_Init();BoardWheels_Enable(1);BoardWheels_Tick(401);
 assert(cmd==0xfe && tx_len==10);
 ack(402,1,0xfe,2,0);reply[3]=0x6b;BoardWheels_Tick(402);
 BoardWheels_Tick(403);
 assert(cmd==0xf3 && tx[0]==1);
 ack(403,1,0xf3,2,0);reply[3]=0x6b;BoardWheels_Tick(403);
 BoardWheels_Tick(404);
 assert(cmd==0xf3 && tx[0]==2);
 ack(404,2,0xf3,2,0);reply[3]=0x6b;BoardWheels_Tick(404);
 BoardWheels_Set(15,15);BoardWheels_Tick(405);
 assert(cmd==0xf6 && tx_len==16);
 BoardWheels_Tick(425);BoardWheels_Tick(426);
 assert(cmd==0xf6 && tx_len==16);
 BoardWheels_Tick(446);BoardWheels_Tick(447);
 assert(cmd==0xf6 && tx_len==16);
 BoardWheels_Tick(467);BoardWheels_Tick(468);
 assert(cmd==0x36 && tx[0]==1 && tx_len==3);
 puts("wheel-motor integration passed: per-wheel enable ack, direction, rpm, feedback, zero stop");
 return 0;
}

/* 从独立编码的线上字节验证真实comm→pose→world，防止只测结构体绕过符号/字节序。 */
#include "world.h"
#include "usart.h"
#include "board_imu.h"
#include "board_wheels.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
UART_HandleTypeDef huart3={USART3};
DMA_HandleTypeDef hdma_usart3_rx;
static uint8_t *ring;
static unsigned cursor, pending;
static BoardImuSample sample;
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}
void __set_PRIMASK(uint32_t mask){(void)mask;}
void Error_Handler(void){assert(0);}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;ring=p;cursor=0;hdma_usart3_rx.remaining=n;return HAL_OK;}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h,uint16_t n);
uint8_t BoardImu_Take(BoardImuSample *out)
{if(!pending)return 0;pending=0;*out=sample;return 1;}
uint8_t BoardWheels_Feedback(float d[2],uint32_t ms[2]){(void)d;(void)ms;return 0;}
static void step(uint32_t ms)
{
 comm_step(ms);sample=(BoardImuSample){{0,0,16384},{0,0,0},ms};pending=1;
 Pose_Step(ms,1,0,comm_frame());World_Step(ms,comm_frame());
}
static void send(uint8_t b[12])
{
 /* 独立按协议计算CRC，不调用生产实现。 */
 uint16_t crc=0xffff;
 for(unsigned i=2;i<10;i++){
  crc^=(uint16_t)b[i]<<8;
  for(unsigned j=0;j<8;j++)crc=(crc&0x8000)?(uint16_t)((crc<<1)^0x1021):(uint16_t)(crc<<1);
 }
 b[10]=(uint8_t)crc;b[11]=(uint8_t)(crc>>8);
 for(unsigned i=0;i<12;i++){ring[cursor++]=b[i];cursor%=1024;}
 hdma_usart3_rx.remaining=cursor?(uint16_t)(1024-cursor):1024;
 HAL_UARTEx_RxEventCallback(&huart3,0);
}
int main(void)
{
 const float pi=3.14159265358979323846f;
 Pose zones[2]={{-150,1350,pi/2},{150,1350,pi/2}};
 Pose_Init((Pose){300,-500,pi/2},zones);World_Init(zones);comm_init();
 for(uint32_t ms=10;ms<=3030;ms+=10)step(ms);
 assert(World_Get()->status==WORLD_NO_FRAME);
 /* x=-100: 9C FF，y=200: C8 00，yaw=-9000: D8 DC。 */
 uint8_t bytes[12]={0xaa,0x55,1,2,0x9c,0xff,0xc8,0,0xd8,0xdc,0,0};
 send(bytes);step(3040);
 const WorldSnapshot *w=World_Get();assert(w->status==WORLD_READY && w->block_count==1);
 assert(w->blocks[0].type==2);
 assert(w->blocks[0].body.x_mm==-100 && w->blocks[0].body.y_mm==200);
 assert(fabsf(w->blocks[0].body.theta_rad)<0.0001f);
 assert(fabsf(w->blocks[0].field.x_mm-100)<0.001f);
 assert(fabsf(w->blocks[0].field.y_mm+600)<0.001f);
 assert(fabsf(w->blocks[0].field.theta_rad-pi/2)<0.0001f);
 puts("wire-world passed: CRC, little endian, signed mm/cdeg, field projection");
 return 0;
}

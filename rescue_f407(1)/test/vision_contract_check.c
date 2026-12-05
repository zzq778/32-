/* Host-only: actual Jetson bytes -> production Comm -> Pose -> World -> Field. */
#include "world.h"
#include "field_config.h"
#include "board_imu.h"
#include "board_wheels.h"
#include "usart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "vision_contract_vectors.h"

UART_HandleTypeDef huart3={USART3};
DMA_HandleTypeDef hdma_usart3_rx;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart,uint16_t size);
static uint8_t *ring;
static unsigned cursor,pending;
static BoardImuSample sample;
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}
void __set_PRIMASK(uint32_t value){(void)value;}
void Error_Handler(void){assert(0);}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,uint8_t *bytes,uint16_t size)
{(void)uart;ring=bytes;cursor=0;hdma_usart3_rx.remaining=size;return HAL_OK;}
uint8_t BoardImu_Take(BoardImuSample *out)
{if(!pending)return 0;pending=0;*out=sample;return 1;}
uint8_t BoardWheels_Feedback(float degrees[2],uint32_t ms[2])
{(void)degrees;(void)ms;return 0;}
static void step(uint32_t now)
{
    comm_step(now);sample=(BoardImuSample){{0,0,16384},{0,0,0},now};pending=1;
    Pose_Step(now,1,0,comm_frame());World_Step(now,comm_frame());
}
static void feed(const uint8_t *bytes,unsigned size)
{
    for(unsigned i=0;i<size;i++){ring[cursor++]=bytes[i];cursor%=1024;}
    hdma_usart3_rx.remaining=cursor?(uint16_t)(1024-cursor):1024;
    HAL_UARTEx_RxEventCallback(&huart3,0);
}
static void near(float actual,double expected,double tolerance)
{assert(fabs((double)actual-expected)<=tolerance);}
int main(void)
{
    unsigned regions=0,empty=0;
    for(unsigned k=0;k<sizeof vectors/sizeof vectors[0];k++){
        const VisionVector *v=&vectors[k];Pose zones[2];Field_Init(v->side);
        Field_GetOwnZonePoses(zones);Pose_Init(v->origin,zones);World_Init(zones);comm_init();
        for(uint32_t now=10;now<=3030;now+=10)step(now);
        feed(v->bytes,3);step(3040);assert(comm_frame()->generation==0);
        feed(v->bytes+3,v->size-3);step(3050);
        const CommVisionFrame *frame=comm_frame();
        assert(frame->generation==1 && frame->count==v->count);
        const WorldSnapshot *w=World_Get();assert(w->status==WORLD_READY);
        assert(w->zone_count==v->count && w->block_count==0);
        if(v->count)regions++;else empty++;
        for(unsigned i=0;i<v->count;i++){
            const CommVisionTarget *got=&frame->targets[i],*want=&v->expected[i];
            assert(got->type==want->type && got->x_mm==want->x_mm &&
                   got->y_mm==want->y_mm && got->yaw_cdeg==want->yaw_cdeg);
            const WorldTarget *target=&w->zones[i];assert(target->type==want->type);
            near(target->body.x_mm,want->x_mm,.001);near(target->body.y_mm,want->y_mm,.001);
            near(target->body.theta_rad,0,.00001);
            double c=cos(w->reference.theta_rad),s=sin(w->reference.theta_rad);
            near(target->field.x_mm,w->reference.x_mm+c*want->x_mm-s*want->y_mm,.01);
            near(target->field.y_mm,w->reference.y_mm+s*want->x_mm+c*want->y_mm,.01);
            if(v->exact_landmark){
                Pose landmark;assert(Field_GetOwnZonePoseForVisionType(want->type,&landmark));
                near(target->field.x_mm,landmark.x_mm,.8);
                near(target->field.y_mm,landmark.y_mm,.8);
                near(remainderf(target->field.theta_rad-v->origin.theta_rad,6.28318530718f),0,.0002);
            }
        }
        if(v->exact_landmark){Pose current=Pose_Get();near(current.x_mm,v->origin.x_mm,.2);near(current.y_mm,v->origin.y_mm,.2);}
        near(Pose_Get().theta_rad,v->origin.theta_rad,.00001);
        uint8_t corrupt[COMM_FRAME_MAX];memcpy(corrupt,v->bytes,v->size);corrupt[v->size-1]^=1;
        feed(corrupt,v->size);step(3060);assert(comm_frame()->generation==1);
    }
    printf("vision contract passed: %u vectors, %u region pairs, %u empty frames; CRC/fragmentation/mirrors/pose/world\n",
           (unsigned)(sizeof vectors/sizeof vectors[0]),regions,empty);
    return 0;
}

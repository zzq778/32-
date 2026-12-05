/* 只编入主机测试；用模拟DMA写指针验证实际通信解析器。 */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "../Core/comm/comm_nano.c"
UART_HandleTypeDef huart3={USART3};
DMA_HandleTypeDef hdma_usart3_rx;
static uint8_t *dma_data;
static unsigned write_pos;
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}
void __set_PRIMASK(uint32_t mask){(void)mask;}
void Error_Handler(void){assert(0);}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,uint8_t *p,uint16_t n)
{assert(huart==&huart3 && n==1024);dma_data=p;write_pos=0;hdma_usart3_rx.remaining=n;return HAL_OK;}
static void push(const uint8_t *p,unsigned n)
{
 for(unsigned i=0;i<n;i++){
  dma_data[write_pos]=p[i]; write_pos=(write_pos+1)%1024;
  hdma_usart3_rx.remaining=write_pos ? (uint16_t)(1024-write_pos):1024;
  if(write_pos==512||write_pos==0)HAL_UARTEx_RxEventCallback(&huart3,0);
 }
 HAL_UARTEx_RxEventCallback(&huart3,0); /* 模拟UART IDLE。 */
}
static unsigned frame(uint8_t *out,uint8_t count)
{
 unsigned n=count==0xff?5:5+7*count;
 out[0]=0xaa;out[1]=0x55;out[2]=count;
 for(unsigned i=3;i+2<n;i++)out[i]=(uint8_t)(i*17);
 if(count && count!=0xff)
  for(unsigned i=0;i<count;i++)out[3+7*i]=1;
 uint16_t crc=crc16_ccitt_false(out+2,(uint16_t)(n-4));
 out[n-2]=(uint8_t)crc;out[n-1]=(uint8_t)(crc>>8);
 return n;
}
int main(void)
{
 uint8_t b[229],bad[229];comm_init();
 /* Jetson 尚未启动：主循环持续调度通信也必须立即返回，不发布假帧。 */
 for(unsigned t=0;t<10000;t++)comm_step(t);
 assert(comm_frame()->generation==0);
 unsigned n=frame(b,1);push(b,2);comm_step(1);assert(comm_frame()->generation==0);
 push(b+2,n-2);comm_step(2);assert(comm_frame()->generation==1&&comm_frame()->count==1);
 memcpy(bad,b,n);bad[n-1]^=1;push(bad,n);comm_step(3);assert(comm_frame()->generation==1);
 uint8_t noise[700];memset(noise,0x11,sizeof noise);
 push(noise,700);for(unsigned t=4;t<8;t++)comm_step(t);
 n=frame(b,0);push(b,n);comm_step(8);assert(comm_frame()->generation==2&&comm_frame()->count==0);
 n=frame(b,0xff);push(b,n);comm_step(9);assert(comm_frame()->generation==3&&comm_frame()->count==0xff);
 /* 在DMA环边界附近交错写入与消费，不覆盖尚未解析的字节。 */
 for(unsigned i=0;i<30;i++){
  n=frame(b,1);push(b,n);comm_step(10+i);
  assert(comm_frame()->generation==4+i);
 }
 comm_on_uart_error(); /* 对应 uart_error.c 的 USART3 分发。 */
 comm_step(50); /* 模拟UART错误后的DMA重启。 */
 assert(s_rx_restart_request==0);
 n=frame(b,1);push(b,n);comm_step(51);
 assert(comm_frame()->generation==34);
 /* 长数据流混入随机字节，定期调用解析器，随后验证能继续收完整帧。 */
 uint32_t seed=12345;
 for(unsigned i=0;i<4096;i+=64){
  uint8_t random[64];
  for(unsigned j=0;j<64;j++){seed=seed*1664525U+1013904223U;random[j]=(uint8_t)(seed>>24);}
  push(random,64);comm_step(60+i/64);
 }
 for(unsigned i=0;i<8;i++)comm_step(130+i);
 uint32_t previous=comm_frame()->generation;
 n=frame(b,1);push(b,n);for(unsigned i=0;i<8;i++)comm_step(140+i);
 assert(comm_frame()->generation==previous+1);
 /* 协议允许的最大32目标帧，即使分多次主循环消费也能完整发布。 */
 n=frame(b,32);push(b,n);
 for(unsigned i=0;i<8;i++)comm_step(300+i);
 assert(comm_frame()->generation==previous+2 && comm_frame()->count==32);
 comm_init();
 /* 文档样例：绿色物块，车前450 mm、右侧100 mm。 */
 const uint8_t sample[]={0xaa,0x55,0x01,0x00,0xc2,0x01,0x9c,0xff,0,0,0x02,0xaf};
 for (unsigned i=0;i<30;i++) {
  push(sample,sizeof sample);
  comm_step(i*1000U/15U);
  assert(comm_frame()->generation==i+1);
 }
 assert(comm_frame()->targets[0].x_mm==450 && comm_frame()->targets[0].y_mm==-100);
 for (uint8_t type=6;type<=7;type++) {
  memcpy(b,sample,sizeof sample);
  b[3]=type;
  uint16_t crc=crc16_ccitt_false(b+2,sizeof sample-4U);
  b[10]=(uint8_t)crc;b[11]=(uint8_t)(crc>>8);
  push(b,sizeof sample);comm_step(2000U+type);
  assert(comm_frame()->generation==30);
 }
 return 0;
}

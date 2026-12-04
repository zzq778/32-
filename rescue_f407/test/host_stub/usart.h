#ifndef HOST_USART_H
#define HOST_USART_H
#include <stdint.h>
typedef struct { void *Instance; } UART_HandleTypeDef;
typedef struct { uint16_t remaining; } DMA_HandleTypeDef;
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define USART3 ((void*)3)
extern UART_HandleTypeDef huart3;
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);
#define __HAL_DMA_GET_COUNTER(h) ((h)->remaining)
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart,uint8_t *p,uint16_t n);
void Error_Handler(void);
#endif

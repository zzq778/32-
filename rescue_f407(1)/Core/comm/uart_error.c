/* UART 错误统一入口。
 *
 * USART3（视觉）和 USART2（电机总线）都会进入 HAL_UART_ErrorCallback。
 * 中断里只登记状态，不在中断里调用 HAL_UART_Abort 或重新挂接收：
 * - USART3：comm_on_uart_error() 置重启请求，comm_step 在主循环重启 DMA；
 * - USART2：BoardMotor_OnError() 置错误标志，BoardWheels_Tick 在
 *   主循环结束当前事务并恢复。
 */
#include "usart.h"
#include "comm_nano.h"
#include "board_motor.h"

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        comm_on_uart_error();
    } else if (huart->Instance == USART2) {
        BoardMotor_OnError();
    }
}

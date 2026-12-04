/**
 * @file board_motor.c
 * @brief X42S 电机总线（USART2）非阻塞单事务板级层实现。
 */
#include "board_motor.h"
#include "usart.h"

#include <stddef.h>
#include <string.h>

static uint8_t s_tx[BOARD_MOTOR_TX_MAX];
static uint8_t s_rx[BOARD_MOTOR_RX_MAX];
static uint16_t s_rx_len;
static volatile uint8_t s_rx_done;
static volatile uint8_t s_error;
static volatile uint32_t s_rx_tick;

/* 有界清理 USART2 上残留的旧字节。
 * 广播时若两个电机都回包，或上一笔超时后有迟到字节，下一笔事务会先走这里，
 * 避免把旧回包当成新回包。最多读 16 B（115200 下约 1.4 ms），不等待新字节。 */
static void drain_rx_nonblocking(void)
{
    uint8_t count = 0U;

    /* PE/FE/NE/ORE 共用“读 SR 再读 DR”的清除序列；这里本来也在丢弃旧字节。 */
    if ((__HAL_UART_GET_FLAG(&huart2, UART_FLAG_PE) != RESET) ||
        (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_FE) != RESET) ||
        (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_NE) != RESET) ||
        (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)) {
        __HAL_UART_CLEAR_PEFLAG(&huart2);
    }

    while ((count < 16U) &&
           (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)) {
        (void)huart2.Instance->DR;
        count++;
    }
}

void BoardMotor_Init(void)
{
    s_rx_done = 0U;
    s_error = 0U;
    s_rx_len = 0U;
    s_rx_tick = 0U;

    /* 清空 USART2 收发状态，不发送电机命令。 */
    (void)HAL_UART_Abort(&huart2);
    drain_rx_nonblocking();
}

uint8_t BoardMotor_Start(const uint8_t *tx, uint16_t tx_len, uint16_t rx_len)
{
    if ((tx == NULL) || (tx_len == 0U) || (tx_len > BOARD_MOTOR_TX_MAX) ||
        (rx_len == 0U) || (rx_len > BOARD_MOTOR_RX_MAX)) {
        return 0U;
    }

    /* 上一次错误可能在空闲期发生；先终止 HAL 残留状态，再开始新事务。 */
    if (s_error != 0U) {
        s_error = 0U;
        (void)HAL_UART_Abort(&huart2);
    }

    if ((huart2.gState != HAL_UART_STATE_READY) ||
        (huart2.RxState != HAL_UART_STATE_READY)) {
        return 0U;
    }

    drain_rx_nonblocking();

    memcpy(s_tx, tx, tx_len);
    s_rx_len = rx_len;
    s_rx_done = 0U;
    s_rx_tick = 0U;

    /* 先挂接收：X42S 可能很快回包，不能等发送完成再开接收。 */
    if (HAL_UART_Receive_IT(&huart2, s_rx, rx_len) != HAL_OK) {
        return 0U;
    }

    if (HAL_UART_Transmit_IT(&huart2, s_tx, tx_len) != HAL_OK) {
        (void)HAL_UART_AbortReceive(&huart2);
        return 0U;
    }

    return 1U;
}

uint8_t BoardMotor_StartBroadcast(const uint8_t *commands,
                                  uint16_t commands_len,
                                  uint16_t rx_len)
{
    uint8_t packet[BOARD_MOTOR_TX_MAX];
    uint16_t total_len;

    if ((commands == NULL) || (commands_len == 0U)) {
        return 0U;
    }

    /* 00 AA + 2 B 总长度 + 命令区 + 结尾 6B。 */
    total_len = (uint16_t)(commands_len + 5U);
    if (total_len > BOARD_MOTOR_TX_MAX) {
        return 0U;
    }

    packet[0] = 0x00U;
    packet[1] = 0xAAU;
    packet[2] = (uint8_t)(total_len >> 8U);
    packet[3] = (uint8_t)total_len;
    memcpy(&packet[4], commands, commands_len);
    packet[4U + commands_len] = 0x6BU;

    return BoardMotor_Start(packet, total_len, rx_len);
}

uint8_t BoardMotor_Poll(uint8_t *out, uint16_t out_cap, uint16_t *out_len)
{
    if ((s_error != 0U) || (s_rx_done == 0U) ||
        (out == NULL) || (out_len == NULL)) {
        return 0U;
    }

    if (out_cap < s_rx_len) {
        /* 缓冲不足时保留回包，调用者可换足够大的缓冲再取。 */
        return 0U;
    }

    /* 收满回包不代表发送中断已经结束，等 HAL 释放发送缓冲再交付结果。 */
    if (huart2.gState != HAL_UART_STATE_READY) return 0U;

    memcpy(out, s_rx, s_rx_len);
    *out_len = s_rx_len;
    s_rx_done = 0U;
    return 1U;
}

void BoardMotor_Cancel(void)
{
    (void)HAL_UART_Abort(&huart2);
    s_rx_done = 0U;
    s_error = 0U;
    s_rx_len = 0U;
}

uint8_t BoardMotor_IsBusy(void)
{
    if ((huart2.gState != HAL_UART_STATE_READY) ||
        (huart2.RxState != HAL_UART_STATE_READY)) {
        return 1U;
    }
    return 0U;
}

uint32_t BoardMotor_LastRxTick(void)
{
    return s_rx_tick;
}

void BoardMotor_OnError(void)
{
    s_error = 1U;
    s_rx_done = 0U;
}

uint8_t BoardMotor_TakeError(void)
{
    uint8_t error = s_error;

    s_error = 0U;
    return error;
}

/* -------------------------------------------------------------------------- */
/* HAL IT 回调：只记录完成，不解析协议                                        */
/* -------------------------------------------------------------------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        s_rx_tick = HAL_GetTick();
        s_rx_done = 1U;
    }
}

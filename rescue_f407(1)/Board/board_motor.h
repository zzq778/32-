/**
 * @file board_motor.h
 * @brief X42S 电机总线（USART2）非阻塞单事务板级层。
 *
 * 职责边界：
 * - 只负责“发一帧、收固定长度回包”，不解析电机语义，也不决定何时发。
 * - 一次只允许一个事务；事务未完成时 Start 返回 0。
 * - 接收使用 HAL_UART_Receive_IT 固定长度；回复长度由调用者给出。
 * - 不在中断里解析协议；回调只记录完成标志和时刻。
 * - 超时由上层判断：超时后调用 BoardMotor_Cancel() 结束本次事务。
 *
 * USART2 错误由 Core/comm/uart_error.c 的 HAL_UART_ErrorCallback 统一分发
 * 到 BoardMotor_OnError()。中断里只置错误标志；主循环通过
 * BoardMotor_TakeError() 取走，随后 Cancel 并结束当前事务。
 *
 * 本层定义了强符号 HAL_UART_RxCpltCallback，只处理 USART2。其他 UART
 * HAL_UART_RxCpltCallback 由本文件实现；USART3 视觉链路使用 DMA + IDLE。
 */
#ifndef BOARD_MOTOR_H
#define BOARD_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 单事务最大长度；广播两轮 8 B 速度命令共 21 B，留余量。 */
#define BOARD_MOTOR_TX_MAX   32U
#define BOARD_MOTOR_RX_MAX   32U

/**
 * @brief 清空本层状态并中止 USART2 上可能残留的 IT 收发。
 *
 * 不发送任何电机命令；外设初始化后调用一次。
 */
void BoardMotor_Init(void);

/**
 * @brief 启动一次 USART2 IT 事务。
 * @param tx     待发送字节，函数会复制到内部缓冲。
 * @param tx_len 发送长度，1..BOARD_MOTOR_TX_MAX。
 * @param rx_len 期望回包长度，1..BOARD_MOTOR_RX_MAX。
 * @return 1=已启动；0=参数错误或 USART2 忙。
 *
 * 先挂接收再发命令，避免短回包在发送完成前到达而丢失。
 */
uint8_t BoardMotor_Start(const uint8_t *tx, uint16_t tx_len, uint16_t rx_len);

/**
 * @brief 启动一次 X42S 多电机广播事务（手册 5.3.1）。
 * @param commands    已拼好的各电机完整命令，每条命令自带地址和结尾 0x6B。
 * @param commands_len 命令区总长度。
 * @param rx_len      期望回包总长度；运动命令通常只有地址 1 回 4 B。
 * @return 1=已启动；0=参数错误或 USART2 忙。
 *
 * 本函数负责广播帧封装：
 *
 *   00 AA <总字节数高> <总字节数低> <commands...> 6B
 *
 * 总字节数 = commands_len + 5（2 B 头 + 2 B 长度 + 命令区 + 1 B 结尾 6B）。
 * 不解析 commands 内容，也不判断命令是停止/使能/速度/查询。
 *
 * 手册注意：多电机运动命令默认只有地址 1 电机回 4 B 确认帧，用于避免
 * 总线冲突；地址 2 执行但不回包。若实际两个电机都回包，多出的字节由
 * 下一次 Start 前的非阻塞 RX 清理丢弃。
 */
uint8_t BoardMotor_StartBroadcast(const uint8_t *commands,
                                  uint16_t commands_len,
                                  uint16_t rx_len);

/**
 * @brief 取走已收满的回包。
 * @param out      输出缓冲。
 * @param out_cap  输出缓冲容量。
 * @param out_len  返回实际回包长度。
 * @return 1=取到一帧；0=尚未收满或参数错误。
 *
 * 只在主循环调用；取走后清除完成标志。
 */
uint8_t BoardMotor_Poll(uint8_t *out, uint16_t out_cap, uint16_t *out_len);

/**
 * @brief 中止当前 IT 收发并清空完成标志。
 *
 * 用于超时、协议失配或上层主动放弃；不重发、不重连。
 */
void BoardMotor_Cancel(void);

/**
 * @brief USART2 是否仍在事务中。
 * @return 1=发送或接收状态非 READY；0=空闲。
 */
uint8_t BoardMotor_IsBusy(void);

/**
 * @brief 最近一次接收完成时的 HAL tick。
 * @return HAL_GetTick() 值；0 表示本层尚未收到完整回包。
 */
uint32_t BoardMotor_LastRxTick(void);

/**
 * @brief USART2 错误回调入口，只允许在中断上下文置标志。
 *
 * 由 uart_error.c 调用；不在这里调用 HAL_UART_Abort，避免在中断里改动
 * 正在收发的 HAL 状态。
 */
void BoardMotor_OnError(void);

/**
 * @brief 主循环取走并清除 USART2 错误标志。
 * @return 1=自上次取走后发生过错误；0=没有待处理错误。
 */
uint8_t BoardMotor_TakeError(void);

#ifdef __cplusplus
}
#endif
#endif /* BOARD_MOTOR_H */

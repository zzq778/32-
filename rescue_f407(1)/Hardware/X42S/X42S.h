/**
 * @file X42S.h
 * @brief ZDT X42S 第二代闭环步进电机，Emm 固件，自由协议固定 0x6B 校验。
 * STM32F407VET6 / HAL / USART2: PA2 TX -> 电机 RX，PA3 RX <- 电机 TX。
 * TTL 接口必须共地并匹配逻辑电平；RS485/RS232 接口不能直接接 MCU 引脚。
 * 工程已配置 USART2=115200/8N1；电机也须设为相同波特率、UART 端口功能。
 * 不定义 huart2、GPIO/MSP、中断或 HAL 回调；Init 不发送命令，不使能电机。
 *
 * 默认要求电机 Response=Receive，仅返回接收确认；关闭定时主动上报。
 * 本驱动独占串口，不能同时用于 printf、DMA/IT 接收或另一驱动。
 * 每条指令前会丢弃旧接收数据；不保留主动到位通知，查询状态判断到位。
 * 固定校验字节不能校验数据完整性；协议无事务序号，延迟的同功能码回包
 * 无法与本次应答区分。超时不等于电机未动作，禁止盲目重发相对位置指令。
 * 所有调用均为阻塞式；在 HAL tick 正常的主循环/线程调用，串行访问总线。
 *
 * 示例 (main.c USER CODE 区域):
 *   #include "X42S.h"
 *   static X42S_HandleTypeDef motor;
 *   // HAL_Init、系统时钟和 MX_USART2_UART_Init() 之后，地址按电机实际设置:
 *   if (X42S_Init(&motor, &huart2, 1) != X42S_OK) { Error_Handler(); }
 *   uint8_t state;
 *   X42S_StatusTypeDef result = X42S_ReadState(&motor, &state);
 *   // 由应用确认机械条件后主动调用使能/运动函数；初始化不会自动转动。
 *   // X42S_SetEnabled(&motor, 1, 0);
 *   // X42S_MovePulses(&motor, X42S_CW, 60, 100, 3200, X42S_REL_TARGET, 0);
 *   // 默认 1.8 度电机、16细分时 3200脉冲=1圈，其他细分不能照搬。
 *   // X42S_Stop(&motor, 0);
 */
#ifndef X42S_H
#define X42S_H
#ifdef __cplusplus
extern "C" {
#endif
#include "stm32f4xx_hal.h"

typedef enum {
    X42S_OK = 0,              /**< 收到电机正确应答；运动命令不代表已到位 */
    X42S_SENT,                /**< 仅串口发送成功，没有确认电机执行 */
    X42S_ERROR_ARGUMENT,
    X42S_ERROR_NOT_INITIALIZED,
    X42S_ERROR_BUSY,
    X42S_ERROR_UART,
    X42S_ERROR_TIMEOUT,
    X42S_ERROR_PROTOCOL,
    X42S_ERROR_REJECTED,      /**< 电机返回 E2/EE，详见 last_reply_code */
    X42S_ERROR_LIMIT          /**< 返回 12/22：零点/限位等条件阻止运动 */
} X42S_StatusTypeDef;

typedef enum { X42S_CW = 0, X42S_CCW = 1 } X42S_DirectionTypeDef;
typedef enum {
    X42S_REL_TARGET = 0, /**< 相对上一输入目标位置 */
    X42S_ABSOLUTE = 1,   /**< 相对坐标零点的绝对位置，direction 为正负号 */
    X42S_REL_ACTUAL = 2  /**< 相对当前实时位置 */
} X42S_MoveModeTypeDef;

#define X42S_STATE_ENABLED    0x01U
#define X42S_STATE_REACHED    0x02U
#define X42S_STATE_STALL      0x04U
#define X42S_STATE_PROTECTED  0x08U
#define X42S_HOME_RUNNING     0x04U
#define X42S_HOME_FAILED      0x08U

typedef struct {
    UART_HandleTypeDef *uart;
    uint32_t timeout_ms;      /**< 每次发送/接收阶段的超时，默认100ms，10..5000 */
    uint32_t last_hal_error;
    uint8_t address;          /**< 单机地址1..255；不使用0作为设备句柄地址 */
    uint8_t wait_ack;         /**< 默认1；改为0后控制函数返回 X42S_SENT，读取仍等应答 */
    uint8_t last_reply_code;  /**< 最近控制应答，发送新命令时清零 */
    uint8_t initialized;
} X42S_HandleTypeDef;

typedef struct {
    uint8_t negative;
    uint32_t magnitude;      /**< Emm实时位置：65536单位/圈，不是输入脉冲数 */
    double degrees;          /**< 带符号角度 */
} X42S_PositionTypeDef;

typedef struct { uint16_t firmware; uint16_t hardware; } X42S_VersionTypeDef;

X42S_StatusTypeDef X42S_Init(X42S_HandleTypeDef *dev, UART_HandleTypeDef *uart, uint8_t address);
X42S_StatusTypeDef X42S_SetEnabled(X42S_HandleTypeDef *dev, uint8_t enabled, uint8_t sync);
/** speed_rpm=0..3000；acceleration=0..255档，0直接启动，非0越大加速越快。
 * sync=1 仅缓存，需调用 StartSyncAll 触发；方向必须是CW或CCW。
 */
X42S_StatusTypeDef X42S_SetSpeed(X42S_HandleTypeDef *dev, X42S_DirectionTypeDef direction,
                               uint16_t speed_rpm, uint8_t acceleration, uint8_t sync);
X42S_StatusTypeDef X42S_MovePulses(X42S_HandleTypeDef *dev, X42S_DirectionTypeDef direction,
                                 uint16_t speed_rpm, uint8_t acceleration, uint32_t pulses,
                                 X42S_MoveModeTypeDef mode, uint8_t sync);
/** 立即停止(sync=0)或缓存停止(sync=1)；回零过程请用 AbortHome。 */
X42S_StatusTypeDef X42S_Stop(X42S_HandleTypeDef *dev, uint8_t sync);
/** 广播触发同步，始终仅发送，返回 SENT；可能产生地址1的应答。
 * 使用同一串口上的任一有效句柄，驱动会在下次事务前清理残留应答。
 */
X42S_StatusTypeDef X42S_StartSyncAll(X42S_HandleTypeDef *dev);
/** mode=0就近/1方向/2碰撞/3限位/4坐标零点/5上次掉电位置。
 * 回零参数、限位接线须预先正确配置；本函数不改这些配置。
 */
X42S_StatusTypeDef X42S_Home(X42S_HandleTypeDef *dev, uint8_t mode, uint8_t sync);
X42S_StatusTypeDef X42S_AbortHome(X42S_HandleTypeDef *dev);
/** 只清零当前位置坐标；不是保存单圈回零原点。 */
X42S_StatusTypeDef X42S_ZeroPosition(X42S_HandleTypeDef *dev);
X42S_StatusTypeDef X42S_ClearProtection(X42S_HandleTypeDef *dev);
/* 读取失败不修改输出变量。查询不等待运动结束。 */
X42S_StatusTypeDef X42S_ReadState(X42S_HandleTypeDef *dev, uint8_t *state);
X42S_StatusTypeDef X42S_ReadHomeState(X42S_HandleTypeDef *dev, uint8_t *state);
X42S_StatusTypeDef X42S_ReadVoltage(X42S_HandleTypeDef *dev, uint16_t *millivolts);
X42S_StatusTypeDef X42S_ReadSpeed(X42S_HandleTypeDef *dev, int32_t *rpm);
X42S_StatusTypeDef X42S_ReadPosition(X42S_HandleTypeDef *dev, X42S_PositionTypeDef *position);
X42S_StatusTypeDef X42S_ReadVersion(X42S_HandleTypeDef *dev, X42S_VersionTypeDef *version);
#ifdef __cplusplus
}
#endif
#endif

/** @file X42S.c
 * 协议依据：厂家 ZDT_X42S 用户手册 V1.0.5，4.1、5.2、5.3、5.4、5.5。
 * 仅 Emm 固件，TTL，自由协议固定0x6B；无堆分配，无HAL回调冲突。
 */
#include "X42S.h"
#include <stddef.h>
#include <string.h>

static X42S_StatusTypeDef check(const X42S_HandleTypeDef *dev)
{
    if (dev == NULL) { return X42S_ERROR_ARGUMENT; }
    if ((dev->initialized == 0U) || (dev->uart == NULL)) { return X42S_ERROR_NOT_INITIALIZED; }
    if ((dev->address == 0U) || (dev->timeout_ms < 10U) ||
        (dev->timeout_ms > 5000U) || (dev->wait_ack > 1U)) { return X42S_ERROR_ARGUMENT; }
    return X42S_OK;
}

static X42S_StatusTypeDef hal_status(X42S_HandleTypeDef *dev, HAL_StatusTypeDef status)
{
    dev->last_hal_error = HAL_UART_GetError(dev->uart);
    switch (status) {
    case HAL_OK: return X42S_OK;
    case HAL_BUSY: return X42S_ERROR_BUSY;
    case HAL_TIMEOUT: return X42S_ERROR_TIMEOUT;
    default: return X42S_ERROR_UART;
    }
}

static void be16(uint8_t *out, uint16_t value)
{ out[0] = (uint8_t)(value >> 8U); out[1] = (uint8_t)value; }
static void be32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value >> 24U); out[1] = (uint8_t)(value >> 16U);
    out[2] = (uint8_t)(value >> 8U); out[3] = (uint8_t)value;
}
static uint16_t get16(const uint8_t *in)
{ return (uint16_t)(((uint16_t)in[0] << 8U) | in[1]); }
static uint32_t get32(const uint8_t *in)
{ return ((uint32_t)in[0] << 24U) | ((uint32_t)in[1] << 16U) | ((uint32_t)in[2] << 8U) | in[3]; }

/* 有界清理旧回包；持续主动上报时返回BUSY，不继续发送新的运动指令。 */
static X42S_StatusTypeDef drain(X42S_HandleTypeDef *dev)
{
    uint8_t byte;
    uint32_t count, start = HAL_GetTick();
    for (count = 0U; count < 64U; ++count) {
        HAL_StatusTypeDef result = HAL_UART_Receive(dev->uart, &byte, 1U, 1U);
        if (result == HAL_TIMEOUT) { dev->last_hal_error = HAL_UART_GetError(dev->uart); return X42S_OK; }
        if (result != HAL_OK) { return hal_status(dev, result); }
        if ((uint32_t)(HAL_GetTick() - start) >= 10U) { break; }
    }
    return X42S_ERROR_BUSY;
}

/* 按固定长度匹配帧，不用0x6B作为任意位置的分隔符：数据中也可能有0x6B。
 * 滑动窗口丢弃无关字节/其他功能码帧，整个接收阶段使用单一超时预算。
 */
static X42S_StatusTypeDef receive_frame(X42S_HandleTypeDef *dev, uint8_t code,
                                       uint8_t *out, uint8_t length)
{
    uint8_t window[8], count = 0U;
    uint32_t start = HAL_GetTick();
    for (;;) {
        uint8_t byte;
        uint32_t elapsed = (uint32_t)(HAL_GetTick() - start);
        HAL_StatusTypeDef result;
        if (elapsed >= dev->timeout_ms) { return X42S_ERROR_TIMEOUT; }
        result = HAL_UART_Receive(dev->uart, &byte, 1U, dev->timeout_ms - elapsed);
        if (result != HAL_OK) { return hal_status(dev, result); }
        if (count == length) { memmove(window, &window[1], (size_t)length - 1U); --count; }
        window[count++] = byte;
        if ((count == length) && (window[0] == dev->address) &&
            (window[1] == code) && (window[length - 1U] == 0x6BU)) {
            memcpy(out, window, length);
            return X42S_OK;
        }
    }
}

static X42S_StatusTypeDef transaction(X42S_HandleTypeDef *dev, uint8_t *command,
                                     uint16_t length, uint8_t *reply, uint8_t reply_length)
{
    X42S_StatusTypeDef status = check(dev);
    if (status != X42S_OK) { return status; }
    dev->last_reply_code = 0U;
    dev->last_hal_error = HAL_UART_GetError(dev->uart);
    if ((HAL_UART_GetState(dev->uart) != HAL_UART_STATE_READY) ||
        (dev->uart->RxState != HAL_UART_STATE_READY)) { return X42S_ERROR_BUSY; }
    status = drain(dev);
    if (status != X42S_OK) { return status; }
    status = hal_status(dev, HAL_UART_Transmit(dev->uart, command, length, dev->timeout_ms));
    if (status != X42S_OK) { return status; }
    if (reply_length == 0U) { return X42S_SENT; }
    return receive_frame(dev, command[1], reply, reply_length);
}

static X42S_StatusTypeDef control(X42S_HandleTypeDef *dev, uint8_t *cmd, uint16_t length)
{
    uint8_t reply[4];
    X42S_StatusTypeDef status = check(dev);
    if (status != X42S_OK) { return status; }
    cmd[0] = dev->address;
    status = transaction(dev, cmd, length, reply, (dev->wait_ack != 0U) ? 4U : 0U);
    if (status != X42S_OK) { return status; }
    dev->last_reply_code = reply[2];
    switch (reply[2]) {
    case 0x02U: return X42S_OK;
    case 0x12U: case 0x22U: return X42S_ERROR_LIMIT;
    case 0xE2U: case 0xEEU: return X42S_ERROR_REJECTED;
    default: return X42S_ERROR_PROTOCOL;
    }
}

static X42S_StatusTypeDef query(X42S_HandleTypeDef *dev, uint8_t code, uint8_t *reply, uint8_t length)
{
    uint8_t command[3] = {0U, code, 0x6BU};
    X42S_StatusTypeDef status = check(dev);
    if (status != X42S_OK) { return status; }
    command[0] = dev->address;
    return transaction(dev, command, (uint16_t)sizeof(command), reply, length);
}

X42S_StatusTypeDef X42S_Init(X42S_HandleTypeDef *dev, UART_HandleTypeDef *uart, uint8_t address)
{
    if ((dev == NULL) || (uart == NULL) || (address == 0U)) { return X42S_ERROR_ARGUMENT; }
    dev->initialized = 0U;
    if ((uart->Instance != USART2) || (uart->Init.WordLength != UART_WORDLENGTH_8B) ||
        (uart->Init.StopBits != UART_STOPBITS_1) || (uart->Init.Parity != UART_PARITY_NONE) ||
        (uart->Init.Mode != UART_MODE_TX_RX) || (uart->Init.HwFlowCtl != UART_HWCONTROL_NONE)) {
        return X42S_ERROR_ARGUMENT;
    }
    if (HAL_UART_GetState(uart) != HAL_UART_STATE_READY) { return X42S_ERROR_BUSY; }
    dev->uart = uart; dev->address = address; dev->timeout_ms = 100U;
    dev->wait_ack = 1U; dev->last_reply_code = 0U; dev->last_hal_error = HAL_UART_ERROR_NONE;
    dev->initialized = 1U;
    return X42S_OK;
}

X42S_StatusTypeDef X42S_SetEnabled(X42S_HandleTypeDef *dev, uint8_t enabled, uint8_t sync)
{
    uint8_t cmd[6] = {0U,0xF3U,0xABU,enabled,sync,0x6BU};
    if ((enabled > 1U) || (sync > 1U)) { return X42S_ERROR_ARGUMENT; }
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

X42S_StatusTypeDef X42S_SetSpeed(X42S_HandleTypeDef *dev, X42S_DirectionTypeDef direction,
                               uint16_t speed_rpm, uint8_t acceleration, uint8_t sync)
{
    uint8_t cmd[8] = {0U,0xF6U,0U,0U,0U,acceleration,sync,0x6BU};
    if (((unsigned int)direction > 1U) || (speed_rpm > 3000U) || (sync > 1U)) {
        return X42S_ERROR_ARGUMENT;
    }
    cmd[2] = (uint8_t)direction; be16(&cmd[3], speed_rpm);
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

X42S_StatusTypeDef X42S_MovePulses(X42S_HandleTypeDef *dev, X42S_DirectionTypeDef direction,
                                 uint16_t speed_rpm, uint8_t acceleration, uint32_t pulses,
                                 X42S_MoveModeTypeDef mode, uint8_t sync)
{
    uint8_t cmd[13] = {0U,0xFDU,0U,0U,0U,acceleration,0U,0U,0U,0U,0U,sync,0x6BU};
    if (((unsigned int)direction > 1U) || ((unsigned int)mode > 2U) ||
        (speed_rpm > 3000U) || (sync > 1U)) { return X42S_ERROR_ARGUMENT; }
    cmd[2] = (uint8_t)direction; be16(&cmd[3], speed_rpm);
    be32(&cmd[6], pulses); cmd[10] = (uint8_t)mode;
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

X42S_StatusTypeDef X42S_Stop(X42S_HandleTypeDef *dev, uint8_t sync)
{
    uint8_t cmd[5] = {0U,0xFEU,0x98U,sync,0x6BU};
    if (sync > 1U) { return X42S_ERROR_ARGUMENT; }
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

X42S_StatusTypeDef X42S_StartSyncAll(X42S_HandleTypeDef *dev)
{
    uint8_t cmd[4] = {0U,0xFFU,0x66U,0x6BU};
    return transaction(dev, cmd, (uint16_t)sizeof(cmd), NULL, 0U);
}

X42S_StatusTypeDef X42S_Home(X42S_HandleTypeDef *dev, uint8_t mode, uint8_t sync)
{
    uint8_t cmd[5] = {0U,0x9AU,mode,sync,0x6BU};
    if ((mode > 5U) || (sync > 1U)) { return X42S_ERROR_ARGUMENT; }
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

X42S_StatusTypeDef X42S_AbortHome(X42S_HandleTypeDef *dev)
{
    uint8_t cmd[4] = {0U,0x9CU,0x48U,0x6BU};
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}
X42S_StatusTypeDef X42S_ZeroPosition(X42S_HandleTypeDef *dev)
{
    uint8_t cmd[4] = {0U,0x0AU,0x6DU,0x6BU};
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}
X42S_StatusTypeDef X42S_ClearProtection(X42S_HandleTypeDef *dev)
{
    uint8_t cmd[4] = {0U,0x0EU,0x52U,0x6BU};
    return control(dev, cmd, (uint16_t)sizeof(cmd));
}

static X42S_StatusTypeDef read_flag(X42S_HandleTypeDef *dev, uint8_t code, uint8_t *value)
{
    uint8_t reply[4]; X42S_StatusTypeDef status;
    if (value == NULL) { return X42S_ERROR_ARGUMENT; }
    status = query(dev, code, reply, (uint8_t)sizeof(reply));
    if (status == X42S_OK) { *value = reply[2]; }
    return status;
}
X42S_StatusTypeDef X42S_ReadState(X42S_HandleTypeDef *dev, uint8_t *state)
{ return read_flag(dev, 0x3AU, state); }
X42S_StatusTypeDef X42S_ReadHomeState(X42S_HandleTypeDef *dev, uint8_t *state)
{ return read_flag(dev, 0x3BU, state); }
X42S_StatusTypeDef X42S_ReadVoltage(X42S_HandleTypeDef *dev, uint16_t *millivolts)
{
    uint8_t reply[5]; X42S_StatusTypeDef status;
    if (millivolts == NULL) { return X42S_ERROR_ARGUMENT; }
    status = query(dev, 0x24U, reply, (uint8_t)sizeof(reply));
    if (status == X42S_OK) { *millivolts = get16(&reply[2]); }
    return status;
}
X42S_StatusTypeDef X42S_ReadSpeed(X42S_HandleTypeDef *dev, int32_t *rpm)
{
    uint8_t reply[6]; X42S_StatusTypeDef status;
    if (rpm == NULL) { return X42S_ERROR_ARGUMENT; }
    status = query(dev, 0x35U, reply, (uint8_t)sizeof(reply));
    if (status != X42S_OK) { return status; }
    if (reply[2] > 1U) { return X42S_ERROR_PROTOCOL; }
    *rpm = (reply[2] == 0U) ? (int32_t)get16(&reply[3]) : -(int32_t)get16(&reply[3]);
    return X42S_OK;
}
X42S_StatusTypeDef X42S_ReadPosition(X42S_HandleTypeDef *dev, X42S_PositionTypeDef *position)
{
    uint8_t reply[8]; X42S_StatusTypeDef status; X42S_PositionTypeDef result;
    if (position == NULL) { return X42S_ERROR_ARGUMENT; }
    status = query(dev, 0x36U, reply, (uint8_t)sizeof(reply));
    if (status != X42S_OK) { return status; }
    if (reply[2] > 1U) { return X42S_ERROR_PROTOCOL; }
    result.negative = reply[2]; result.magnitude = get32(&reply[3]);
    result.degrees = (double)result.magnitude * (360.0 / 65536.0);
    if (result.negative != 0U) { result.degrees = -result.degrees; }
    *position = result;
    return X42S_OK;
}
X42S_StatusTypeDef X42S_ReadVersion(X42S_HandleTypeDef *dev, X42S_VersionTypeDef *version)
{
    uint8_t reply[7]; X42S_StatusTypeDef status;
    if (version == NULL) { return X42S_ERROR_ARGUMENT; }
    status = query(dev, 0x1FU, reply, (uint8_t)sizeof(reply));
    if (status == X42S_OK) { version->firmware = get16(&reply[2]); version->hardware = get16(&reply[4]); }
    return status;
}

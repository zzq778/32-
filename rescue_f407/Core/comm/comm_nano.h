#ifndef COMM_H
#define COMM_H

#include <stdint.h>

/* comm 负责 K230 到 STM32 的 USART3 链路。
 *
 * 当前实现阶段: 1024B 循环 DMA + 收帧状态机 + CRC/type 校验 + 最新帧发布
 *   USART3 -> 1024B 循环 DMA -> comm_step
 *   SEEK_HEADER -> READ_COUNT -> COLLECT_FRAME
 *
 * 通信层只保留协议检查:
 *   - 帧头、N、长度、CRC
 *   - type 是否在 0..5
 * 不解释目标类别，不判断视觉测量是否正确。
 * N=0xFF 故障帧也校验 CRC 后发布，count 保持 0xFF，无目标负载；
 * 是否按故障处理由上层根据 count 决定。
 *
 * 线上帧:
 *   AA 55 | N | N * 7B | CRC_L CRC_H
 *   每个目标 7B: type, x_mm(i16 LE), y_mm(i16 LE), yaw_cdeg(i16 LE)
 *   原点为车轴中点，X 向前、Y 向左，单位毫米。当前 yaw 应为 0，业务层忽略。
 *   N = 0..32  : 帧长 5 + 7N
 *   N = 0xFF   : 5B 故障帧，无目标负载
 *   N = 33..254: 非法，进入重同步
 */

#define COMM_MAX_TARGETS 32U
#define COMM_TYPE_MAX     5U
#define COMM_FRAME_MAX   (5U + 7U * COMM_MAX_TARGETS)

typedef struct {
    uint8_t type;
    int16_t x_mm;
    int16_t y_mm;
    int16_t yaw_cdeg;     /* 原始角度字段，仅供诊断。 */
} CommVisionTarget;

typedef struct {
    CommVisionTarget targets[COMM_MAX_TARGETS];
    uint8_t count;        /* 线上原始 count，包含 0xFF */
    uint16_t crc;         /* 线上 CRC，校验通过后才发布 */
    uint32_t generation;  /* 每发布一帧 +1 */
    uint32_t rx_ms;       /* 发布时的 now_ms */
} CommVisionFrame;

/* 上电调用一次，复位解析器并启动接收。 */
void comm_init(void);

/* 主循环调用，推进收帧状态机；每轮最多处理固定字节数。 */
void comm_step(uint32_t now_ms);

/* 最新一帧，只读。generation 变化表示有新帧。 */
const CommVisionFrame *comm_frame(void);

/* 由 uart_error.c 在 USART3 错误中断里调用：登记 DMA 重启请求。
 * 实际重启仍在 comm_step 的主循环上下文完成。 */
void comm_on_uart_error(void);

#endif /* COMM_H */

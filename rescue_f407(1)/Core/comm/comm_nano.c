#include "comm_nano.h"
#include "usart.h"

#include <string.h>

/* USART3 -> 1024B 循环 DMA -> comm_step 流式解析。
 *
 * 解析分三段:
 *   SEEK_HEADER -> READ_COUNT -> COLLECT_FRAME
 *
 * 收满候选帧后按基线 4.4/4.5:
 *   - 校验 CRC16/CCITT-FALSE
 *   - 校验 type 是否在 0..5 的协议范围
 *   - 通过后解码目标，最后只发布本轮最新一帧
 *   - 失败时只排除候选第一字节，在剩余后缀里重新找 AA 55
 *
 * 每次 comm_step 最多消费 256B，最多校验 4 个候选帧。
 */

#define COMM_DMA_RING_SIZE       1024U
#define COMM_DMA_RING_MASK       (COMM_DMA_RING_SIZE - 1U)
#define COMM_STEP_MAX_BYTES       256U
#define COMM_MAX_CANDIDATE_CHECKS 4U

extern DMA_HandleTypeDef hdma_usart3_rx;

typedef enum {
    COMM_PARSE_SEEK_HEADER = 0,  /* 找 AA 55，保留末尾单独 AA */
    COMM_PARSE_READ_COUNT,       /* 读 N，决定 5+7N 还是 5 */
    COMM_PARSE_COLLECT_FRAME     /* 收满预期长度 */
} CommParseState;

static CommParseState s_parse_state;
static uint8_t s_candidate[COMM_FRAME_MAX];
static uint16_t s_candidate_len;
static uint16_t s_expected_len;

/* 本轮候选校验预算：基线 4.5 最多 4 个候选帧。 */
static uint8_t s_checks_left;
static uint8_t s_validation_pending; /* 预算用完，候选已收满但尚未校验 */
static uint8_t s_parse_stop;         /* 预算用完，停止本轮继续喂字节 */

/* 待提交结果: 同一轮多份有效帧只保留最后一份。 */
static CommVisionFrame s_pending;
static uint8_t s_has_pending;

static CommVisionFrame s_frame;

/* HAL 在帧错误/噪声/溢出时会中止 DMA 接收。
 * 这里只记一个请求，由 comm_step 在主循环上下文重新启动接收，
 * 避免在中断里同时改动解析器和 DMA 进度。
 */
static volatile uint8_t s_rx_restart_request;

/* DMA 环与进度。
 *
 * produced 只由 DMA 事件回调更新；consumed 只由 comm_step 更新。
 * 两者都是累计字节数，差值用无符号运算，跨 uint32_t 回绕仍然成立。
 */
static uint8_t s_dma_ring[COMM_DMA_RING_SIZE];
static volatile uint32_t s_dma_produced;
static uint32_t s_dma_consumed;
static uint16_t s_dma_last_pos;

/* -------------------------------------------------------------------------- */
/* DMA 接收进度                                                               */
/* -------------------------------------------------------------------------- */

static uint32_t dma_produced_snapshot(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t produced;

    __disable_irq();
    produced = s_dma_produced;
    __set_PRIMASK(primask);

    return produced;
}

/* HT、TC、IDLE 共用同一个进度入口。
 *
 * 读取当前 DMA 写入位置，与上次记录位置比较得到新增字节；
 * 不把延后处理的 HT/TC 历史位置当成当前位置。
 */
static void dma_progress_update(void)
{
    uint16_t pos = (uint16_t)(COMM_DMA_RING_SIZE -
                              __HAL_DMA_GET_COUNTER(&hdma_usart3_rx));
    uint16_t delta;

    if (pos >= s_dma_last_pos) {
        delta = (uint16_t)(pos - s_dma_last_pos);
    } else {
        delta = (uint16_t)((COMM_DMA_RING_SIZE - s_dma_last_pos) + pos);
    }

    s_dma_last_pos = pos;
    s_dma_produced += delta;
}

/* -------------------------------------------------------------------------- */
/* CRC / 小端读取                                                             */
/* -------------------------------------------------------------------------- */

static uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;

    while (len-- > 0U) {
        crc ^= (uint16_t)(*data++) << 8;

        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

static int16_t read_i16_le(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* -------------------------------------------------------------------------- */
/* 候选帧校验 / 发布                                                          */
/* -------------------------------------------------------------------------- */

static int candidate_crc_ok(uint16_t len)
{
    uint16_t crc_calc;
    uint16_t crc_rx;

    crc_calc = crc16_ccitt_false(&s_candidate[2], (uint16_t)(len - 4U));
    crc_rx = (uint16_t)s_candidate[len - 2U] |
             ((uint16_t)s_candidate[len - 1U] << 8);

    return (crc_calc == crc_rx) ? 1 : 0;
}

/* type 只做协议范围检查: 0..5。
 * 这里不解释目标类别，也不判断视觉测量是否正确。
 */
static int candidate_types_ok(uint8_t count)
{
    if (count == 0xFFU) {
        return 1;
    }

    for (uint8_t i = 0U; i < count; i++) {
        uint8_t type = s_candidate[3U + (uint16_t)i * 7U];

        if (type > COMM_TYPE_MAX) {
            return 0;
        }
    }

    return 1;
}

static void decode_candidate(uint8_t count, uint16_t crc_rx)
{
    memset(&s_pending, 0, sizeof(s_pending));

    s_pending.count = count;
    s_pending.crc = crc_rx;

    if (count != 0xFFU) {
        for (uint8_t i = 0U; i < count; i++) {
            const uint8_t *p = &s_candidate[3U + (uint16_t)i * 7U];

            s_pending.targets[i].type = p[0];
            s_pending.targets[i].x_mm = read_i16_le(&p[1]);
            s_pending.targets[i].y_mm = read_i16_le(&p[3]);
            s_pending.targets[i].yaw_cdeg = read_i16_le(&p[5]);
        }
    }
}

static void publish_pending(uint32_t now_ms)
{
    uint32_t generation;

    if (s_has_pending == 0U) {
        return;
    }

    generation = s_frame.generation + 1U;
    s_frame = s_pending;
    s_frame.generation = generation;
    s_frame.rx_ms = now_ms;
    s_has_pending = 0U;
}

/* -------------------------------------------------------------------------- */
/* 收帧状态机                                                                 */
/* -------------------------------------------------------------------------- */

static void parser_reset(void)
{
    s_parse_state = COMM_PARSE_SEEK_HEADER;
    s_candidate_len = 0U;
    s_expected_len = 0U;
    s_validation_pending = 0U;
}

/* 在候选缓冲的 [start, len-1] 里找下一个 AA 55。
 *
 * 找到: 把从该位置开始的后缀移到缓冲开头，继续按当前状态处理。
 * 找不到: 只保留末尾单独一个 AA，否则清空。
 */
static void parser_scan_suffix(uint16_t start);
static void parser_finish_candidate(void);

/* 候选已经以 AA 55 开头，处理 count 和长度。 */
static void parser_after_header(void)
{
    uint8_t count;

    if (s_candidate_len < 2U) {
        parser_reset();
        return;
    }

    if (s_candidate_len == 2U) {
        s_parse_state = COMM_PARSE_READ_COUNT;
        s_expected_len = 0U;
        return;
    }

    count = s_candidate[2];

    if (count <= COMM_MAX_TARGETS) {
        s_expected_len = (uint16_t)(5U + 7U * (uint16_t)count);
    } else if (count == 0xFFU) {
        s_expected_len = 5U;
    } else {
        /* 非法 N 也计入本轮候选校验预算，避免反复递归扫描后缀。 */
        if (s_checks_left == 0U) {
            parser_reset();
            s_parse_stop = 1U;
            return;
        }
        s_checks_left--;
        parser_scan_suffix(1U);
        return;
    }

    s_parse_state = COMM_PARSE_COLLECT_FRAME;

    if (s_candidate_len >= s_expected_len) {
        /* 后缀里可能已经包含完整帧，直接校验。 */
        parser_finish_candidate();
    }
}

/* 校验候选缓冲开头的第一帧。
 *
 * 通过: 解码到 s_pending，消费这一帧；如果后缀还有数据，继续找下一帧。
 * 失败: 只排除第一字节，在剩余后缀里重新找 AA 55。
 */
static void parser_finish_candidate(void)
{
    uint8_t count;
    uint16_t crc_rx;
    uint16_t len;

    if ((s_expected_len < 5U) || (s_candidate_len < s_expected_len)) {
        parser_reset();
        return;
    }

    if (s_checks_left == 0U) {
        s_validation_pending = 1U;
        s_parse_stop = 1U;
        return;
    }
    s_checks_left--;

    count = s_candidate[2];
    len = s_expected_len;
    crc_rx = (uint16_t)s_candidate[len - 2U] |
             ((uint16_t)s_candidate[len - 1U] << 8);

    if ((candidate_crc_ok(len) != 0) && (candidate_types_ok(count) != 0)) {
        decode_candidate(count, crc_rx);
        s_has_pending = 1U;
        s_validation_pending = 0U;

        if (s_candidate_len > len) {
            uint16_t remain = (uint16_t)(s_candidate_len - len);

            memmove(s_candidate, &s_candidate[len], remain);
            s_candidate_len = remain;
            parser_scan_suffix(0U);
        } else {
            s_candidate_len = 0U;
            s_parse_state = COMM_PARSE_SEEK_HEADER;
            s_expected_len = 0U;
        }
    } else {
        s_validation_pending = 0U;
        parser_scan_suffix(1U);
    }
}

static void parser_scan_suffix(uint16_t start)
{
    uint16_t i;

    for (i = start; (uint16_t)(i + 1U) < s_candidate_len; i++) {
        if ((s_candidate[i] == 0xAAU) &&
            (s_candidate[i + 1U] == 0x55U)) {
            uint16_t remain = (uint16_t)(s_candidate_len - i);

            memmove(s_candidate, &s_candidate[i], remain);
            s_candidate_len = remain;
            parser_after_header();
            return;
        }
    }

    if ((s_candidate_len > 0U) &&
        (s_candidate[s_candidate_len - 1U] == 0xAAU)) {
        s_candidate[0] = 0xAAU;
        s_candidate_len = 1U;
        s_parse_state = COMM_PARSE_SEEK_HEADER;
        s_expected_len = 0U;
        s_validation_pending = 0U;
    } else {
        parser_reset();
    }
}

static void parser_feed(uint8_t byte)
{
    if (s_parse_stop != 0U) {
        return;
    }

    switch (s_parse_state) {
    case COMM_PARSE_SEEK_HEADER:
        if (s_candidate_len == 0U) {
            if (byte == 0xAAU) {
                s_candidate[0] = byte;
                s_candidate_len = 1U;
            }
        } else if (byte == 0x55U) {
            s_candidate[1] = byte;
            s_candidate_len = 2U;
            s_parse_state = COMM_PARSE_READ_COUNT;
        } else if (byte == 0xAAU) {
            /* AA AA 55：保留最后一个 AA。 */
            s_candidate[0] = byte;
            s_candidate_len = 1U;
        } else {
            s_candidate_len = 0U;
        }
        break;

    case COMM_PARSE_READ_COUNT:
        if (s_candidate_len >= COMM_FRAME_MAX) {
            parser_reset();
            break;
        }

        s_candidate[s_candidate_len++] = byte;
        parser_after_header();
        break;

    case COMM_PARSE_COLLECT_FRAME:
        if (s_candidate_len >= COMM_FRAME_MAX) {
            parser_reset();
            break;
        }

        s_candidate[s_candidate_len++] = byte;

        if (s_candidate_len >= s_expected_len) {
            parser_finish_candidate();
        }
        break;

    default:
        parser_reset();
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                   */
/* -------------------------------------------------------------------------- */

void comm_init(void)
{
    memset(&s_frame, 0, sizeof(s_frame));
    memset(&s_pending, 0, sizeof(s_pending));
    memset(s_dma_ring, 0, sizeof(s_dma_ring));

    s_has_pending = 0U;
    s_checks_left = COMM_MAX_CANDIDATE_CHECKS;
    s_parse_stop = 0U;

    s_dma_produced = 0U;
    s_dma_consumed = 0U;
    s_dma_last_pos = 0U;

    parser_reset();

    /* 循环 DMA 持续接收；IDLE 只通知进度，不停止接收。 */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_dma_ring,
                                     COMM_DMA_RING_SIZE) != HAL_OK) {
        Error_Handler();
    }
}

void comm_step(uint32_t now_ms)
{
    uint32_t produced;
    uint32_t available;

    /* 上一轮 USART3 出错时 HAL 会停掉 DMA 和 IDLE 中断。
     * 重新起接收，并丢弃出错前未处理完的半帧。
     */
    if (s_rx_restart_request != 0U) {
        parser_reset();
        s_has_pending = 0U;
        s_dma_produced = 0U;
        s_dma_consumed = 0U;
        s_dma_last_pos = 0U;

        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_dma_ring,
                                         COMM_DMA_RING_SIZE) == HAL_OK) {
            s_rx_restart_request = 0U;
        }
    }

    s_checks_left = COMM_MAX_CANDIDATE_CHECKS;
    s_parse_stop = 0U;

    /* 上一轮预算用完时，候选已收满但还没校验；先补完这次校验。 */
    if (s_validation_pending != 0U) {
        s_validation_pending = 0U;

        if ((s_parse_state == COMM_PARSE_COLLECT_FRAME) &&
            (s_candidate_len >= s_expected_len)) {
            parser_finish_candidate();
        } else {
            parser_reset();
        }
    }

    produced = dma_produced_snapshot();
    available = produced - s_dma_consumed;

    /* 未消费量达到环容量：候选作废，consumed 对齐最新 produced。 */
    if (available >= COMM_DMA_RING_SIZE) {
        parser_reset();
        s_has_pending = 0U;
        s_dma_consumed = produced;
        return;
    }

    if (available > COMM_STEP_MAX_BYTES) {
        available = COMM_STEP_MAX_BYTES;
    }

    while ((available > 0U) && (s_parse_stop == 0U)) {
        parser_feed(s_dma_ring[s_dma_consumed & COMM_DMA_RING_MASK]);
        s_dma_consumed++;
        available--;
    }

    /* 处理后再看一次生产进度；处理期间若被 DMA 追上，按溢出处理。 */
    produced = dma_produced_snapshot();
    if ((produced - s_dma_consumed) >= COMM_DMA_RING_SIZE) {
        parser_reset();
        s_has_pending = 0U;
        s_dma_consumed = produced;
    }

    publish_pending(now_ms);
}

const CommVisionFrame *comm_frame(void)
{
    return &s_frame;
}

/* -------------------------------------------------------------------------- */
/* DMA 接收事件回调                                                           */
/* -------------------------------------------------------------------------- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;                         /* 位置以 DMA 当前计数器为准 */

    if (huart->Instance == USART3) {
        dma_progress_update();
    }
}

/* 帧错误/噪声/溢出会让 HAL 中止 DMA 接收。
 * 这里只登记重启请求，实际重启放在 comm_step。
 * 跨 UART 的错误分发在 Core/comm/uart_error.c；本文件只处理 USART3 状态。
 */
void comm_on_uart_error(void)
{
    s_rx_restart_request = 1U;
}

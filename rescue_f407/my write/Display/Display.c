#include "Display.h"

#include "board_oled.h"
#include "decision.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#define OLED_COLUMNS          21U
#define OLED_ROWS              8U
#define UART_HEX_FIRST_ROW     2U
#define UART_BYTES_PER_ROW    (OLED_COLUMNS / 3U)
#define UART_BYTES_PER_PAGE   ((OLED_ROWS - UART_HEX_FIRST_ROW) * UART_BYTES_PER_ROW)
#define UART_CHUNK_BYTES     256U
#define UART_IDLE_MS           2U
#define UART_STALE_MS       600000U

extern DMA_HandleTypeDef hdma_usart3_rx;

/* OLED 用独立游标旁读同一个 DMA 环，不消费决策层的数据。 */
static const volatile uint8_t *dma_ring;
static uint16_t dma_size, dma_cursor;
static uint8_t pending_bytes[UART_CHUNK_BYTES], shown_bytes[UART_CHUNK_BYTES];
static unsigned pending_length, shown_length;
static uint32_t last_byte_ms, uart_generation;
#define UART_PAGE_MS        1000U

static const char *state_text(uint32_t state)
{
    static const char *const labels[] = {
        [DECISION_WAIT_STARTUP] = "WAIT STARTUP",
        [DECISION_SEARCH_SCAN] = "SEARCH SCAN",
        [DECISION_CAPTURE_GO] = "CAPTURE DRIVE",
        [DECISION_CAPTURE_ALIGN] = "CAPTURE ALIGN",
        [DECISION_CAPTURE_SETTLE] = "CAPTURE SETTLE",
        [DECISION_CAPTURE_LOWER] = "CAPTURE LOWER",
        [DECISION_DELIVER_GO] = "DELIVER DRIVE",
        [DECISION_DELIVER_ALIGN] = "DELIVER ALIGN",
        [DECISION_DELIVER_SETTLE] = "DELIVER SETTLE",
        [DECISION_DELIVER_RAISE] = "DELIVER RAISE",
        [DECISION_DELIVER_REVERSE] = "DELIVER REVERSE",
        [DECISION_DELIVER_TURN] = "DELIVER TURN",
        [DECISION_DELIVER_RETRY] = "DELIVER RETRY",
        [DECISION_DELIVER_BACKOFF] = "DELIVER BACKOFF",
        [DECISION_RECOVER] = "RECOVER",
        [DECISION_SPREAD_CHECK] = "SPREAD CHECK",
        [DECISION_SPREAD_SWEEP] = "SPREAD SWEEP",
    };

    if (state < sizeof labels / sizeof labels[0] && labels[state]) {
        return labels[state];
    }
    return "UNKNOWN";
}

static void show_row(uint8_t row, const char *text)
{
    static char shown[OLED_ROWS][OLED_COLUMNS];
    char line[OLED_COLUMNS + 1U];
    size_t length = strlen(text);
    if (length > OLED_COLUMNS) {
        length = OLED_COLUMNS;
    }
    memcpy(line, text, length);
    memset(line + length, ' ', OLED_COLUMNS - length);
    line[OLED_COLUMNS] = '\0';

    /* 只刷有变化的行，补空格覆盖之前较长的内容。 */
    if (memcmp(shown[row], line, OLED_COLUMNS) != 0) {
        memcpy(shown[row], line, OLED_COLUMNS);
        BoardOled_Text(0U, row, line);
    }
}

static void publish_uart_bytes(void)
{
    memcpy(shown_bytes, pending_bytes, pending_length);
    shown_length = pending_length;
    pending_length = 0U;
    ++uart_generation;
}

static void capture_uart_bytes(uint32_t now_ms)
{
    if (pending_length != 0U && now_ms - last_byte_ms >= UART_IDLE_MS) {
        publish_uart_bytes();
    }
    if (dma_size == 0U) {
        return;
    }

    const unsigned remaining = __HAL_DMA_GET_COUNTER(&hdma_usart3_rx);
    if (remaining > dma_size) {
        return;
    }
    const unsigned end = remaining == 0U ? 0U : dma_size - remaining;
    if (dma_cursor == end) {
        return;
    }

    /* 以短空闲间隔分组；持续数据满 256 字节即提交，不等协议校验。 */
    if (now_ms - last_byte_ms >= UART_STALE_MS) {
        shown_length = 0U;
    }
    last_byte_ms = now_ms;
    do {
        pending_bytes[pending_length++] = dma_ring[dma_cursor++];
        if (dma_cursor == dma_size) {
            dma_cursor = 0U;
        }
        if (pending_length == sizeof pending_bytes) {
            publish_uart_bytes();
        }
    } while (dma_cursor != end);
}

HAL_StatusTypeDef __real_HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                                      uint8_t *data, uint16_t size);

HAL_StatusTypeDef __wrap_HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                                      uint8_t *data, uint16_t size)
{
    if (uart == &huart3 && dma_size != 0U) {
        /* HAL 重启 DMA 前读完旧环里已收到的字节。 */
        capture_uart_bytes(HAL_GetTick());
    }

    const HAL_StatusTypeDef result = __real_HAL_UARTEx_ReceiveToIdle_DMA(uart, data, size);
    if (uart == &huart3 && result == HAL_OK) {
        if (pending_length != 0U) {
            publish_uart_bytes();
        }
        if (dma_size == 0U) {
            /* 从首次启动 USART3 接收起计算开机等待时间。 */
            last_byte_ms = HAL_GetTick();
        }
        dma_ring = data;
        dma_size = size;
        dma_cursor = 0U;
    }
    return result;
}

static void show_hex_page(const uint8_t *bytes, unsigned length, unsigned page)
{
    static const char hex[] = "0123456789ABCDEF";
    unsigned offset = page * UART_BYTES_PER_PAGE;
    for (uint8_t row = UART_HEX_FIRST_ROW; row < OLED_ROWS; ++row) {
        char line[OLED_COLUMNS + 1U];
        unsigned pos = 0U;
        for (unsigned col = 0; col < UART_BYTES_PER_ROW && offset < length; ++col) {
            const uint8_t byte = bytes[offset++];
            if (col != 0U) {
                line[pos++] = ' ';
            }
            line[pos++] = hex[byte >> 4];
            line[pos++] = hex[byte & 0x0FU];
        }
        line[pos] = '\0';
        show_row(row, line);
    }
}

static void show_uart(uint32_t now_ms)
{
    static uint32_t shown_generation, page_started_ms;
    static int shown_recent = -1;
    static unsigned page;

    capture_uart_bytes(now_ms);
    const int recent = now_ms - last_byte_ms < UART_STALE_MS;
    const unsigned length = recent ? shown_length : 0U;
    const unsigned pages = (length + UART_BYTES_PER_PAGE - 1U) / UART_BYTES_PER_PAGE;
    const unsigned previous_page = page;
    if (shown_recent != 1 || pages < 2U || page >= pages) {
        page = 0U;
        page_started_ms = now_ms;
    } else if (now_ms - page_started_ms >= UART_PAGE_MS) {
        page = (page + 1U) % pages;
        page_started_ms = now_ms;
    }

    if (shown_recent == recent &&
        (!recent || (shown_generation == uart_generation && previous_page == page))) {
        return;
    }
    shown_recent = recent;
    shown_generation = uart_generation;

    char line[OLED_COLUMNS + 1U];
    if (length != 0U) {
        snprintf(line, sizeof line, "UART3 %huB P%hhu/%hhu",
                 (unsigned short)length, (unsigned char)(page + 1U), (unsigned char)pages);
        show_row(1U, line);
    } else {
        show_row(1U, recent ? "UART3 Waiting" : "UART3 None");
    }
    show_hex_page(shown_bytes, length, page);
}

void Display_Update(uint32_t now_ms)
{
    static const char *shown_text;
    const char *text = state_text(Decision_GetStatus()->state);
    if (shown_text != text) {
        char line[OLED_COLUMNS + 1U];
        snprintf(line, sizeof line, "DEC %s", text);
        show_row(0U, line);
        shown_text = text;
    }
    show_uart(now_ms);
}

/* 由链接器接入现有主循环，决策结束后读取本轮状态。 */
void __real_Decision_Step(uint32_t now_ms);

void __wrap_Decision_Step(uint32_t now_ms)
{
    __real_Decision_Step(now_ms);
    Display_Update(HAL_GetTick());
}

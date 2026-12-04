/**
 * @file OLED.c
 * @brief SSD1306 128x64 HAL 驱动，含 ASCII 字模与显存绘图。
 * 协议依据 Solomon Systech SSD1306 Rev 1.5 数据手册：
 * https://www.olimex.com/Products/Modules/LCD/MOD-OLED-128x64/resources/SSD1306.pdf
 */
#include "OLED.h"
#include "main.h"
#include "i2c.h"
#define OLED_WORD_IMPLEMENTATION
#include "word.h"
#undef OLED_WORD_IMPLEMENTATION
#include <stddef.h>
#include <string.h>

static uint8_t drawable(const OLED_HandleTypeDef *dev, OLED_ColorTypeDef color)
{
    return (uint8_t)((dev != NULL) && (dev->initialized != 0U) &&
                    ((color == OLED_BLACK) || (color == OLED_WHITE)));
}

static OLED_StatusTypeDef check_device(const OLED_HandleTypeDef *dev)
{
    if (dev == NULL) { return OLED_ERROR_ARGUMENT; }
    if (dev->initialized == 0U) {
        return OLED_ERROR_NOT_INITIALIZED;
    }
    return OLED_OK;
}

/* Hardware I2C2: PB10 SCL, PB11 SDA. Preserve the original drawing API. */
static OLED_StatusTypeDef bus_status(OLED_HandleTypeDef *dev, HAL_StatusTypeDef status)
{
    dev->last_hal_error = HAL_I2C_GetError(&hi2c2);
    if (status == HAL_OK) return OLED_OK;
    if (status == HAL_TIMEOUT) return OLED_ERROR_TIMEOUT;
    if (status == HAL_BUSY) return OLED_ERROR_BUSY;
    return OLED_ERROR_I2C;
}

static OLED_StatusTypeDef probe_address(OLED_HandleTypeDef *dev)
{
    return bus_status(dev, HAL_I2C_IsDeviceReady(&hi2c2,
        (uint16_t)(dev->config.address << 1), 2U, dev->config.timeout_ms));
}

static OLED_StatusTypeDef write_bytes(OLED_HandleTypeDef *dev, uint8_t control,
                                      uint8_t *bytes, uint16_t length)
{
    /* Mem_Write emits control and payload in ONE I2C transaction. */
    return bus_status(dev, HAL_I2C_Mem_Write(&hi2c2,
        (uint16_t)(dev->config.address << 1), control, I2C_MEMADD_SIZE_8BIT,
        bytes, length, dev->config.timeout_ms));
}

void OLED_GetDefaultConfig(OLED_ConfigTypeDef *config)
{
    if (config == NULL) { return; }
    config->address = OLED_ADDRESS_AUTO;
    config->contrast = 0x7FU;
    config->rotate_180 = 0U;
    config->timeout_ms = 100U;
}

OLED_StatusTypeDef OLED_Init(OLED_HandleTypeDef *dev)
{
    OLED_ConfigTypeDef config;
    OLED_GetDefaultConfig(&config);
    return OLED_InitEx(dev, &config);
}

OLED_StatusTypeDef OLED_InitEx(OLED_HandleTypeDef *dev,
                              const OLED_ConfigTypeDef *config)
{
    OLED_ConfigTypeDef cfg;
    OLED_StatusTypeDef status;
    uint8_t init_commands[] = {
        0xAE,       /* 显示关闭；清显存后再开屏 */
        0xD5,0x80,  /* 显示时钟 */
        0xA8,0x3F,  /* 64 行 */
        0xD3,0x00,  /* 显示偏移 0 */
        0x40,       /* 起始行 0 */
        0x8D,0x14,  /* 启用内部电荷泵 */
        0x20,0x02,  /* 页寻址模式 */
        0xA1,       /* SEG 重映射 */
        0xC8,       /* COM 反向扫描 */
        0xDA,0x12,  /* 128x64 常见面板 COM 引脚配置 */
        0x81,0x7F,  /* 对比度 */
        0xD9,0xF1,  /* 内部电荷泵预充电 */
        0xDB,0x20,  /* VCOMH = 0.77 * VCC */
        0xA4,       /* 跟随 GDDRAM */
        0xA6,       /* 正常显示 */
        0x2E        /* 关闭硬件滚动 */
    };
    if ((dev == NULL) || (config == NULL)) {
        return OLED_ERROR_ARGUMENT;
    }
    cfg = *config; /* 支持再次传入 &dev->config。 */
    if (((cfg.address != OLED_ADDRESS_AUTO) &&
         (cfg.address != OLED_ADDRESS_0X3C) && (cfg.address != OLED_ADDRESS_0X3D)) ||
        (cfg.rotate_180 > 1U) || (cfg.timeout_ms < 20U) || (cfg.timeout_ms > 1000U)) {
        return OLED_ERROR_ARGUMENT;
    }
    dev->initialized = 0U;
    dev->config = cfg;
    dev->last_hal_error = HAL_I2C_ERROR_NONE;
    dev->dirty_pages = 0xFFU;
    memset(dev->buffer, 0, sizeof(dev->buffer));
    HAL_Delay(100U);
    dev->config.address = (cfg.address == OLED_ADDRESS_AUTO) ? OLED_ADDRESS_0X3C : cfg.address;
    status = probe_address(dev);
    if ((status == OLED_ERROR_I2C) && (cfg.address == OLED_ADDRESS_AUTO)) {
        dev->config.address = OLED_ADDRESS_0X3D;
        status = probe_address(dev);
    }
    if (status != OLED_OK) { return status; }
    init_commands[12] = (cfg.rotate_180 == 0U) ? 0xA1U : 0xA0U;
    init_commands[13] = (cfg.rotate_180 == 0U) ? 0xC8U : 0xC0U;
    init_commands[17] = cfg.contrast;
    status = write_bytes(dev, 0x00U, init_commands, (uint16_t)sizeof(init_commands));
    if (status != OLED_OK) { return status; }
    dev->initialized = 1U;
    status = OLED_Update(dev);
    if (status == OLED_OK) { status = OLED_SetDisplay(dev, 1U); }
    if (status != OLED_OK) { dev->initialized = 0U; }
    return status;
}

OLED_StatusTypeDef OLED_Update(OLED_HandleTypeDef *dev)
{
    uint8_t page;
    uint8_t commands[3];
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    for (page = 0U; page < OLED_PAGE_COUNT; ++page) {
        uint8_t mask = (uint8_t)(1U << page);
        if ((dev->dirty_pages & mask) == 0U) { continue; }
        commands[0] = (uint8_t)(0xB0U + page);
        commands[1] = 0x00U;
        commands[2] = 0x10U;
        status = write_bytes(dev, 0x00U, commands, (uint16_t)sizeof(commands));
        if (status != OLED_OK) { return status; }
        status = write_bytes(dev, 0x40U, &dev->buffer[(uint32_t)page * OLED_WIDTH], OLED_WIDTH);
        if (status != OLED_OK) { return status; }
        dev->dirty_pages = (uint8_t)(dev->dirty_pages & (uint8_t)~mask);
    }
    return OLED_OK;
}

OLED_StatusTypeDef OLED_Refresh(OLED_HandleTypeDef *dev)
{
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    dev->dirty_pages = 0xFFU;
    return OLED_Update(dev);
}

OLED_StatusTypeDef OLED_SetDisplay(OLED_HandleTypeDef *dev, uint8_t on)
{
    uint8_t command = (on != 0U) ? 0xAFU : 0xAEU;
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    status = write_bytes(dev, 0x00U, &command, 1U);
    if ((status == OLED_OK) && (on != 0U)) { HAL_Delay(100U); }
    return status;
}

OLED_StatusTypeDef OLED_SetContrast(OLED_HandleTypeDef *dev, uint8_t contrast)
{
    uint8_t commands[2] = {0x81U, contrast};
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    status = write_bytes(dev, 0x00U, commands, (uint16_t)sizeof(commands));
    if (status == OLED_OK) { dev->config.contrast = contrast; }
    return status;
}

OLED_StatusTypeDef OLED_SetInvert(OLED_HandleTypeDef *dev, uint8_t invert)
{
    uint8_t command = (invert != 0U) ? 0xA7U : 0xA6U;
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    return write_bytes(dev, 0x00U, &command, 1U);
}

/* 内部坐标使用 int32_t，避免负坐标及形状右边界溢出 int16_t。 */
static void put_pixel(OLED_HandleTypeDef *dev, int32_t x, int32_t y, OLED_ColorTypeDef color)
{
    uint32_t offset;
    uint8_t mask, value;
    if ((x < 0) || (x >= (int32_t)OLED_WIDTH) ||
        (y < 0) || (y >= (int32_t)OLED_HEIGHT)) { return; }
    offset = ((uint32_t)y / 8U) * OLED_WIDTH + (uint32_t)x;
    mask = (uint8_t)(1U << ((uint32_t)y & 7U));
    value = (color == OLED_WHITE) ? (uint8_t)(dev->buffer[offset] | mask)
                                 : (uint8_t)(dev->buffer[offset] & (uint8_t)~mask);
    if (dev->buffer[offset] != value) {
        dev->buffer[offset] = value;
        dev->dirty_pages = (uint8_t)(dev->dirty_pages | (uint8_t)(1U << ((uint32_t)y / 8U)));
    }
}

void OLED_DrawPixel(OLED_HandleTypeDef *dev, int16_t x, int16_t y, OLED_ColorTypeDef color)
{
    if (drawable(dev, color) == 0U) { return; }
    put_pixel(dev, x, y, color);
}

void OLED_Fill(OLED_HandleTypeDef *dev, OLED_ColorTypeDef color)
{
    uint32_t i;
    uint8_t value = (color == OLED_WHITE) ? 0xFFU : 0x00U;
    if (drawable(dev, color) == 0U) { return; }
    for (i = 0U; i < OLED_BUFFER_SIZE; ++i) {
        if (dev->buffer[i] != value) {
            dev->buffer[i] = value;
            dev->dirty_pages = (uint8_t)(dev->dirty_pages | (uint8_t)(1U << (i / OLED_WIDTH)));
        }
    }
}

void OLED_Clear(OLED_HandleTypeDef *dev) { OLED_Fill(dev, OLED_BLACK); }

void OLED_DrawLine(OLED_HandleTypeDef *dev, int16_t x0, int16_t y0,
                   int16_t x1, int16_t y1, OLED_ColorTypeDef color)
{
    int32_t x = x0, y = y0;
    int32_t dx = (int32_t)x1 - x0, dy = (int32_t)y1 - y0;
    int32_t sx = (dx < 0) ? -1 : 1, sy = (dy < 0) ? -1 : 1;
    int32_t error, twice;
    if (drawable(dev, color) == 0U) { return; }
    if (dx < 0) { dx = -dx; }
    if (dy < 0) { dy = -dy; }
    dy = -dy;
    error = dx + dy;
    for (;;) {
        put_pixel(dev, x, y, color);
        if ((x == x1) && (y == y1)) { break; }
        twice = 2 * error;
        if (twice >= dy) { error += dy; x += sx; }
        if (twice <= dx) { error += dx; y += sy; }
    }
}

void OLED_DrawRect(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   uint16_t width, uint16_t height, uint8_t filled, OLED_ColorTypeDef color)
{
    int32_t col, row;
    int32_t right = (int32_t)x + width - 1;
    int32_t bottom = (int32_t)y + height - 1;
    int32_t left = (x < 0) ? 0 : x, top = (y < 0) ? 0 : y;
    int32_t end_x = (right >= (int32_t)OLED_WIDTH) ? (int32_t)OLED_WIDTH - 1 : right;
    int32_t end_y = (bottom >= (int32_t)OLED_HEIGHT) ? (int32_t)OLED_HEIGHT - 1 : bottom;
    if ((drawable(dev, color) == 0U) || (width == 0U) || (height == 0U)) { return; }
    for (row = top; row <= end_y; ++row) {
        for (col = left; col <= end_x; ++col) {
            if ((filled != 0U) || (col == x) || (col == right) || (row == y) || (row == bottom)) {
                put_pixel(dev, col, row, color);
            }
        }
    }
}

void OLED_DrawChar(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   char ch, uint8_t scale, OLED_ColorTypeDef color)
{
    uint32_t col, row, a, b;
    uint8_t character = (uint8_t)ch;
    OLED_ColorTypeDef background = (color == OLED_WHITE) ? OLED_BLACK : OLED_WHITE;
    if ((drawable(dev, color) == 0U) || ((scale != 1U) && (scale != 2U))) { return; }
    if ((character < 32U) || (character > 126U)) { character = (uint8_t)'?'; }
    for (col = 0U; col < 6U; ++col) {
        uint8_t bits = asc2_0806[(uint32_t)character - 32U][col];
        for (row = 0U; row < 8U; ++row) {
            OLED_ColorTypeDef pixel = ((bits & (uint8_t)(1U << row)) != 0U) ? color : background;
            for (a = 0U; a < scale; ++a) {
                for (b = 0U; b < scale; ++b) {
                    put_pixel(dev, (int32_t)x + (int32_t)(col * scale + a),
                                   (int32_t)y + (int32_t)(row * scale + b), pixel);
                }
            }
        }
    }
}

void OLED_DrawString(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                     const char *text, uint8_t scale, OLED_ColorTypeDef color)
{
    int32_t cx = x, cy = y;
    int32_t cell_width = 6 * (int32_t)scale, cell_height = 8 * (int32_t)scale;
    if ((drawable(dev, color) == 0U) || (text == NULL) ||
        ((scale != 1U) && (scale != 2U)) || (x < 0) || (y < 0) ||
        ((int32_t)x + cell_width > (int32_t)OLED_WIDTH)) { return; }
    while (*text != '\0') {
        char ch = *text++;
        if (cy + cell_height > (int32_t)OLED_HEIGHT) { break; }
        if (ch == '\r') { cx = x; continue; }
        if (ch == '\n') { cx = x; cy += cell_height; continue; }
        if (cx + cell_width > (int32_t)OLED_WIDTH) { cx = x; cy += cell_height; }
        if (cy + cell_height > (int32_t)OLED_HEIGHT) { break; }
        OLED_DrawChar(dev, (int16_t)cx, (int16_t)cy, ch, scale, color);
        cx += cell_width;
    }
}

static void draw_number(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                         uint32_t magnitude, uint8_t negative, uint8_t scale,
                         OLED_ColorTypeDef color)
{
    char text[12]; /* '-' + 10 位 uint32_t + NUL。 */
    uint32_t pos = (uint32_t)sizeof(text) - 1U;
    text[pos] = '\0';
    do {
        text[--pos] = (char)((uint32_t)'0' + magnitude % 10U);
        magnitude /= 10U;
    } while (magnitude != 0U);
    if (negative != 0U) { text[--pos] = '-'; }
    OLED_DrawString(dev, x, y, &text[pos], scale, color);
}

void OLED_DrawUInt(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   uint32_t value, uint8_t scale, OLED_ColorTypeDef color)
{
    draw_number(dev, x, y, value, 0U, scale, color);
}

void OLED_DrawInt(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                  int32_t value, uint8_t scale, OLED_ColorTypeDef color)
{
    /* 无符号减法也正确处理 INT32_MIN，不进行有符号取负溢出。 */
    uint32_t magnitude = (value < 0) ? (0U - (uint32_t)value) : (uint32_t)value;
    draw_number(dev, x, y, magnitude, (uint8_t)(value < 0), scale, color);
}

static void draw_bitmap(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                        uint16_t width, uint16_t height, const uint8_t *bitmap,
                        uint8_t opaque, OLED_ColorTypeDef color, uint8_t page_format)
{
    int32_t col, row;
    int32_t left = (x < 0) ? 0 : x, top = (y < 0) ? 0 : y;
    int32_t end_x = (int32_t)x + width, end_y = (int32_t)y + height;
    uint32_t stride = ((uint32_t)width + 7U) / 8U;
    if ((drawable(dev, color) == 0U) || (bitmap == NULL)) { return; }
    if (end_x > (int32_t)OLED_WIDTH) { end_x = (int32_t)OLED_WIDTH; }
    if (end_y > (int32_t)OLED_HEIGHT) { end_y = (int32_t)OLED_HEIGHT; }
    for (row = top; row < end_y; ++row) {
        for (col = left; col < end_x; ++col) {
            uint32_t src_x = (uint32_t)(col - x), src_y = (uint32_t)(row - y);
            uint8_t bit;
            if (page_format == 0U) {
                bit = (uint8_t)(bitmap[src_y * stride + src_x / 8U] &
                                (uint8_t)(0x80U >> (src_x & 7U)));
            } else {
                bit = (uint8_t)(bitmap[(src_y / 8U) * width + src_x] &
                                (uint8_t)(1U << (src_y & 7U)));
            }
            if (bit != 0U) { put_pixel(dev, col, row, color); }
            else if (opaque != 0U) {
                put_pixel(dev, col, row, (color == OLED_WHITE) ? OLED_BLACK : OLED_WHITE);
            }
        }
    }
}

void OLED_DrawBitmap(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                     uint16_t width, uint16_t height, const uint8_t *bitmap,
                     uint8_t opaque, OLED_ColorTypeDef color)
{
    draw_bitmap(dev, x, y, width, height, bitmap, opaque, color, 0U);
}

void OLED_DrawPageBitmap(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                         uint16_t width, uint16_t height, const uint8_t *bitmap,
                         uint8_t opaque, OLED_ColorTypeDef color)
{
    draw_bitmap(dev, x, y, width, height, bitmap, opaque, color, 1U);
}

OLED_StatusTypeDef OLED_DrawChinese(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                                    uint16_t index, uint8_t size, OLED_ColorTypeDef color)
{
    const uint8_t *glyph;
    OLED_StatusTypeDef status = check_device(dev);
    if (status != OLED_OK) { return status; }
    if (drawable(dev, color) == 0U) { return OLED_ERROR_ARGUMENT; }
    switch (size) {
    case 16U:
        if (index >= sizeof(Hzk1) / sizeof(Hzk1[0])) { return OLED_ERROR_ARGUMENT; }
        glyph = Hzk1[index]; break;
    case 24U:
        if (index >= sizeof(Hzk2) / sizeof(Hzk2[0])) { return OLED_ERROR_ARGUMENT; }
        glyph = Hzk2[index]; break;
    case 32U:
        if (index >= sizeof(Hzk3) / sizeof(Hzk3[0])) { return OLED_ERROR_ARGUMENT; }
        glyph = Hzk3[index]; break;
    case 64U:
        if (index >= sizeof(Hzk4) / sizeof(Hzk4[0])) { return OLED_ERROR_ARGUMENT; }
        glyph = Hzk4[index]; break;
    default: return OLED_ERROR_ARGUMENT;
    }
    OLED_DrawPageBitmap(dev, x, y, size, size, glyph, 1U, color);
    return OLED_OK;
}

#include "board_oled.h"
#include "i2c.h"
#include <string.h>
#include "board_oled_font.inc"

#define OLED_ADDR (0x3CU << 1)
static uint8_t pixels[1024];
static uint8_t tx_page[128]; /* I2C 中断读这份快照，绘图可继续修改 pixels。 */
static uint8_t commands[3];
static volatile uint8_t done, error;
static uint8_t state, page, dirty;

/* HAL 同名回调由 board_i2c_irq.c 统一分发。 */
void BoardOled_OnComplete(void) { done = 1; }
void BoardOled_OnError(void) { error = 1; }

void BoardOled_Init(void)
{
    memset(pixels, 0, sizeof pixels);
    dirty = 0xFF;
    page = 0;
    state = done = error = 0;
    HAL_NVIC_SetPriority(I2C2_EV_IRQn, 3, 0);
    HAL_NVIC_SetPriority(I2C2_ER_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
}

void BoardOled_Clear(void)
{
    memset(pixels, 0, sizeof pixels);
    dirty = 0xFF;
}

void BoardOled_Text(uint8_t column, uint8_t row, const char *text)
{
    if (!text || row >= 8 || column >= 21) return;
    uint8_t *dst = pixels + 128U * row + 6U * column;
    for (; *text && column < 21; ++text, ++column, dst += 6) {
        unsigned char c = (unsigned char)*text;
        if (c < 32 || c > 126) c = '?';
        memcpy(dst, asc2_0806[c - 32U], 6);
    }
    dirty |= (uint8_t)(1U << row);
}

void BoardOled_Tick(void)
{
    /* 0 配置，1 等配置，2 选页，3 等页命令，4 发数据，5 等页数据。 */
    static uint8_t init_cmd[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x20, 0xA4, 0xA6, 0x2E, 0xAF
    };
    if (error) {
        error = 0;
        if (state == 5) dirty |= (uint8_t)(1U << page);
        state = state <= 1 ? 0 : 2;
        return;
    }
    if (state == 0) {
        if (HAL_I2C_Mem_Write_IT(&hi2c2, OLED_ADDR, 0, I2C_MEMADD_SIZE_8BIT,
                                 init_cmd, sizeof init_cmd) == HAL_OK) { done = 0; state = 1; }
    } else if (state == 1) {
        if (done) { done = 0; state = 2; }
    } else if (state == 2) {
        /* 每次只刷一页，给控制与串口留出运行时间。 */
        uint8_t count = 0;
        while (count++ < 8 && !(dirty & (1U << page))) page = (page + 1U) & 7U;
        if (!(dirty & (1U << page))) return;
        commands[0] = 0xB0U + page; commands[1] = 0; commands[2] = 0x10;
        if (HAL_I2C_Mem_Write_IT(&hi2c2, OLED_ADDR, 0, I2C_MEMADD_SIZE_8BIT,
                                 commands, 3) == HAL_OK) { done = 0; state = 3; }
    } else if (state == 3) {
        if (done) { done = 0; state = 4; }
    } else if (state == 4) {
        memcpy(tx_page, pixels + 128U * page, sizeof tx_page);
        if (HAL_I2C_Mem_Write_IT(&hi2c2, OLED_ADDR, 0x40, I2C_MEMADD_SIZE_8BIT,
                                 tx_page, sizeof tx_page) == HAL_OK) {
            /* 传输期间若主循环又改了本页，dirty 会被重新置位。 */
            dirty &= (uint8_t)~(1U << page);
            done = 0; state = 5;
        }
    } else if (done) {
        done = 0;
        page = (page + 1U) & 7U;
        state = 2;
    }
}

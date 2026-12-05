/**
 * @file OLED.h
 * @brief SSD1306 128x64 / STM32F407VET6 硬件 I2C2 驱动。
 *
 * 本工程硬件 I2C2: PB10=SCL, PB11=SDA，复用开漏。
 * 先调用 MX_I2C2_Init()；I2C1 的 PB6/PB7 用于 MPU6050。
 * SCL/SDA 需外部上拉至 3.3V (模块可能自带)，模块与 MCU 必须共地。
 * 适用于内置电荷泵的常见 4 针 SSD1306 模块，不适用于 SH1106。
 * 若模块引出 RES 引脚，须在 Init 前由应用完成硬件复位。
 *
 * 绘图只修改 RAM 显存，调用 OLED_Update() 才显示；坐标单位为像素，
 * 左上角为 (0,0)。内置 ASCII 0x20..0x7E；word.h 提供有限汉字字模。
 * 句柄含 1024 字节显存，建议静态分配，禁止在中断中调用通信 API。
 * 同一 OLED/同一总线必须串行访问；HAL tick 与中断须正常运行。
 *
 * 使用示例 (main.c USER CODE 区域):
 *   #include "OLED.h"
 *   static OLED_HandleTypeDef oled;
 *   // 在 HAL_Init、时钟配置、MX_I2C2_Init() 之后:
 *   if (OLED_Init(&oled) != OLED_OK) { Error_Handler(); }
 *   OLED_DrawString(&oled, 0, 0, "STM32F407VET6", 2, OLED_WHITE);
 *   OLED_DrawString(&oled, 0, 20, "MPU6050 ready", 1, OLED_WHITE);
 *   OLED_DrawInt(&oled, 0, 32, -123, 1, OLED_WHITE);
 *   if (OLED_Update(&oled) != OLED_OK) { Error_Handler(); }
 */
#ifndef OLED_H
#define OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U
#define OLED_PAGE_COUNT          8U
#define OLED_BUFFER_SIZE      1024U
#define OLED_ADDRESS_AUTO        0U
#define OLED_ADDRESS_0X3C     0x3CU
#define OLED_ADDRESS_0X3D     0x3DU

typedef enum {
    OLED_OK = 0,
    OLED_ERROR_ARGUMENT,
    OLED_ERROR_NOT_INITIALIZED,
    OLED_ERROR_I2C,
    OLED_ERROR_TIMEOUT,
    OLED_ERROR_BUSY
} OLED_StatusTypeDef;

typedef enum {
    OLED_BLACK = 0,
    OLED_WHITE = 1
} OLED_ColorTypeDef;

typedef struct {
    uint8_t address;       /**< 未左移的 7 位地址；0=探测 0x3C/0x3D */
    uint8_t contrast;      /**< 0..255，默认 0x7F */
    uint8_t rotate_180;    /**< 0=正常，1=旋转 180 度 */
    uint32_t timeout_ms;   /**< HAL 总线事务超时，20..1000ms，默认 100 */
} OLED_ConfigTypeDef;

/** 初始化后不要直接修改成员；静态定义或 {0} 初始化。 */
typedef struct {
    OLED_ConfigTypeDef config;
    uint8_t buffer[OLED_BUFFER_SIZE]; /**< 页格式，bit0 为一页的顶行 */
    uint32_t last_hal_error;          /**< 最近通信的 HAL_I2C_ERROR_xxx */
    uint8_t dirty_pages;
    uint8_t initialized;
} OLED_HandleTypeDef;

void OLED_GetDefaultConfig(OLED_ConfigTypeDef *config);
/** 自动探测地址、初始化、清屏、开显示；地址应答不能鉴别控制器型号。 */
OLED_StatusTypeDef OLED_Init(OLED_HandleTypeDef *dev);
OLED_StatusTypeDef OLED_InitEx(OLED_HandleTypeDef *dev,
                              const OLED_ConfigTypeDef *config);
/** 只刷新改变的页；失败的页保留待刷新标记，再次调用即可重试。
 * 硬件 I2C2 全屏刷新较慢，建议绘图完成后统一刷新。
 */
OLED_StatusTypeDef OLED_Update(OLED_HandleTypeDef *dev);
/** 强制刷新全部 8 页；不清除显存内容。 */
OLED_StatusTypeDef OLED_Refresh(OLED_HandleTypeDef *dev);
OLED_StatusTypeDef OLED_SetDisplay(OLED_HandleTypeDef *dev, uint8_t on);
OLED_StatusTypeDef OLED_SetContrast(OLED_HandleTypeDef *dev, uint8_t contrast);
OLED_StatusTypeDef OLED_SetInvert(OLED_HandleTypeDef *dev, uint8_t invert);

/* 下列绘图 API 无 I2C 操作；未初始化/空指针/无效参数时不绘制。
 * 超出屏幕的像素被裁剪；颜色仅 OLED_BLACK / OLED_WHITE 有效。
 */
void OLED_Clear(OLED_HandleTypeDef *dev);
void OLED_Fill(OLED_HandleTypeDef *dev, OLED_ColorTypeDef color);
void OLED_DrawPixel(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                    OLED_ColorTypeDef color);
void OLED_DrawLine(OLED_HandleTypeDef *dev, int16_t x0, int16_t y0,
                   int16_t x1, int16_t y1, OLED_ColorTypeDef color);
/** width/height 为像素数；filled=0 画边框，1 画实心。 */
void OLED_DrawRect(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   uint16_t width, uint16_t height, uint8_t filled,
                   OLED_ColorTypeDef color);
/** 5x7 字模 + 间隔组成 6x8 字符单元；scale 仅为 1 (6x8) 或 2 (12x16)。
 * 字符单元以反色背景覆盖；不支持的字符显示为 '?'。
 */
void OLED_DrawChar(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   char ch, uint8_t scale, OLED_ColorTypeDef color);
/** 支持 '\n'/'\r'，到右侧自动换行，底部停止，不滚动。 */
void OLED_DrawString(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                     const char *text, uint8_t scale, OLED_ColorTypeDef color);
void OLED_DrawUInt(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                   uint32_t value, uint8_t scale, OLED_ColorTypeDef color);
void OLED_DrawInt(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                  int32_t value, uint8_t scale, OLED_ColorTypeDef color);
/** 位图为逐行、每字节高位在左，行末补齐字节 (非屏幕的页格式)。
 * 数据至少 ((width+7)/8)*height 字节；opaque=0 只绘制 1 位，1 绘制背景。
 * bitmap 指向的数据不得与 dev->buffer 重叠。
 */
void OLED_DrawBitmap(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                     uint16_t width, uint16_t height, const uint8_t *bitmap,
                     uint8_t opaque, OLED_ColorTypeDef color);

/** 逐页、页内逐列、bit0 在上的字模格式，适用于 word.h 的所有数组。
 * 数据至少 width*((height+7)/8) 字节，不得与显存重叠；支持任意像素位置。
 * 例: OLED_DrawPageBitmap(&oled,0,0,8,16,asc2_1608['A'-' '],1,OLED_WHITE);
 * 使用数组的源文件可 #include "word.h"，不要定义 OLED_WORD_IMPLEMENTATION。
 */
void OLED_DrawPageBitmap(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                         uint16_t width, uint16_t height, const uint8_t *bitmap,
                         uint8_t opaque, OLED_ColorTypeDef color);
/** 按 word.h 字库索引绘制汉字；不是 UTF-8/GBK 字符串解码器。
 * size=16: index=0..10，依次为 中景园电子技术有限公司。
 * size=24/32/64: 目前均只有 index=0 的“中”；非法索引不读字模。
 * 例: OLED_DrawChinese(&oled,0,0,0,16,OLED_WHITE); OLED_Update(&oled);
 */
OLED_StatusTypeDef OLED_DrawChinese(OLED_HandleTypeDef *dev, int16_t x, int16_t y,
                                    uint16_t index, uint8_t size, OLED_ColorTypeDef color);

#ifdef __cplusplus
}
#endif
#endif /* OLED_H */

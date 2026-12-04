#ifndef BOARD_OLED_H
#define BOARD_OLED_H
#include <stdint.h>
/* SSD1306 128x64，I2C2，地址 0x3C。显存绘图不访问总线。
 * 每轮 Tick 最多启动一笔 I2C 事务，屏幕仅用于状态显示，避免占用决策循环。 */
void BoardOled_Init(void);
void BoardOled_Clear(void);
void BoardOled_Text(uint8_t column, uint8_t row, const char *text);
void BoardOled_Tick(void);
#endif

#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

/* 在每次决策更新后调用，显示决策状态和 USART3 收到的原始字节。 */
void Display_Update(uint32_t now_ms);

#endif

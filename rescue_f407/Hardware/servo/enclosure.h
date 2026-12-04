#ifndef ENCLOSURE_H
#define ENCLOSURE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    ENCLOSURE_UP = 0,
    ENCLOSURE_DOWN = 1,
    ENCLOSURE_MOVING = 2
} Enclosure_State;

/* On boot, command the enclosure toward UP and report MOVING for 2500 ms.
 * Consumers poll Enclosure_GetState(); there is no separate done event. */
void Enclosure_Init(uint32_t now_ms);
void Enclosure_Tick(uint32_t now_ms);

/* Returns true when the command is accepted. MOVING ignores new commands.
 * If already at target, returns true immediately. */
bool Enclosure_Request(uint8_t target, uint32_t now_ms);

Enclosure_State Enclosure_GetState(void);
uint8_t Enclosure_GetTarget(void);

#endif /* ENCLOSURE_H */

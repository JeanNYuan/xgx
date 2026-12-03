#ifndef SG90_TEST_PROTOCOL_H
#define SG90_TEST_PROTOCOL_H
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    uint32_t enabled, frequency_hz, pulse_us, period_us;
    uint32_t fault, last_touch_ms, commands, rx_errors;
} Sg90State;
typedef struct { uint32_t sequence; int code; bool changed; } Sg90Reply;
void Sg90_Init(volatile Sg90State *state);
Sg90Reply Sg90_Command(volatile Sg90State *state, const char *line, uint32_t now);
bool Sg90_Expire(volatile Sg90State *state, uint32_t now);
#endif

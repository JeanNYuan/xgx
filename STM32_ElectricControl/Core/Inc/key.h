#ifndef KEY_H
#define KEY_H

#include <stdbool.h>
#include <stdint.h>

/* On-board keys of the ATK M144Z-M4 (STM32F407) board.

   KEY0  - PE4   (schematic: one side to VCC, so a press reads HIGH; needs a
                  pull-DOWN, which is what Key_Init() configures)
   WKUP  - PA0   (same wiring, but PA0 is reserved for TIM2_CH1 / stepper STEP
                  in our pin plan, so it is deliberately NOT enabled here)

   Usage: call Key_Update() from the main loop -- every 1..20 ms is fine, it does
   its own 10 ms time-slicing and never blocks. Then read the events. Events are
   latched by Key_Update() and cleared at the START of the next call, so every
   event is visible exactly once: read them once per loop iteration.

   Polled on purpose. There is no interrupt path any more: a mode switch does not
   need microsecond latency, and the software debounce (three identical samples
   in a row, ~30 ms) is what keeps one press from firing two or three times. */

typedef enum
{
    KEY_ID_NONE = 0,
    KEY_ID_KEY0 = 1,
    KEY_ID_COUNT = 2
} KeyId;

/* Configure the GPIO. Polled input, no EXTI line. */
void Key_Init(void);

/* Debounce and event detection. Call this as often as possible from the loop. */
void Key_Update(void);

/* Level, already debounced. */
bool Key_IsDown(KeyId id);

/* Events, valid until the next Key_Update().
   Reminder: this switch reads HIGH when pressed, so "down" is the HIGH level. */
bool Key_WasPressed(KeyId id);      /* debounced level went UP   (button just went down) */
bool Key_WasReleased(KeyId id);     /* debounced level went DOWN (button just came up)   */
bool Key_WasClicked(KeyId id);      /* pressed and released before the long-press time */
bool Key_WasLongPressed(KeyId id);  /* fired once, when the hold passes the threshold */

/* How long the key has been held, 0 when it is up. */
uint32_t Key_HoldMs(KeyId id);

/* Tunables, overridable from the build. */
#ifndef KEY_LONG_PRESS_MS
#define KEY_LONG_PRESS_MS     1000U
#endif
#ifndef KEY_SCAN_MS
#define KEY_SCAN_MS             10U
#endif
#ifndef KEY_DEBOUNCE_COUNT
#define KEY_DEBOUNCE_COUNT       3U
#endif

#endif

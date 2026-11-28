#include "key.h"
#include "main.h"

/* PE4 = KEY0 on the ATK M144Z-M4 STM32F407 board. One side of the switch sits
   on VCC, so pressing it drives the pin HIGH: input + pull-down, active high.
   (Reference: M144Z-M4 user guide ch.11 and the board schematic net "KEY0".) */

#define KEY0_PORT  GPIOE
#define KEY0_PIN   GPIO_PIN_4

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       debounce;      /* consecutive samples disagreeing with stable */
    bool          stable_down;   /* debounced level */
    bool          long_fired;    /* long-press already reported for this hold */
    uint32_t      hold_start_ms;
    /* events, live for one Key_Update() cycle */
    bool          pressed;
    bool          released;
    bool          clicked;
    bool          long_pressed;
} KeyState;

static KeyState keys[KEY_ID_COUNT] =
{
    [KEY_ID_KEY0] = { .port = KEY0_PORT, .pin = KEY0_PIN }
};

static uint32_t last_scan_ms;

static KeyState *StateOf(KeyId id)
{
    if (id <= KEY_ID_NONE || id >= KEY_ID_COUNT)
    {
        return 0;
    }
    return &keys[id];
}

void Key_Init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* Plain input with a pull-down: the switch drives the pin HIGH, so a press
       reads 1. No EXTI line is used -- every event this driver reports is
       debounced in software, which is what a mode switch needs. (An interrupt
       on the raw edge would fire on each bounce and toggle two or three times
       per press.) */
    init.Pin   = KEY0_PIN;
    init.Mode  = GPIO_MODE_INPUT;
    init.Pull  = GPIO_PULLDOWN;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(KEY0_PORT, &init);

    for (uint8_t i = KEY_ID_KEY0; i < KEY_ID_COUNT; ++i)
    {
        keys[i].debounce      = 0U;
        keys[i].stable_down   = false;
        keys[i].long_fired    = false;
        keys[i].hold_start_ms = 0U;
        keys[i].pressed       = false;
        keys[i].released      = false;
        keys[i].clicked       = false;
        keys[i].long_pressed  = false;
    }
    last_scan_ms = HAL_GetTick();
}

static void ScanKey(KeyState *k, uint32_t now)
{
    /* Active high: a set pin means the switch is closed. */
    bool raw_down = (HAL_GPIO_ReadPin(k->port, k->pin) == GPIO_PIN_SET);

    if (raw_down == k->stable_down)
    {
        k->debounce = 0U;
    }
    else if (++k->debounce >= KEY_DEBOUNCE_COUNT)
    {
        k->debounce    = 0U;
        k->stable_down = raw_down;

        if (raw_down)
        {
            k->pressed       = true;
            k->hold_start_ms = now;
            k->long_fired    = false;
        }
        else
        {
            k->released = true;
            if (!k->long_fired)
            {
                /* Released before the long-press threshold: a plain click. */
                k->clicked = true;
            }
        }
    }

    if (k->stable_down && !k->long_fired &&
        (uint32_t)(now - k->hold_start_ms) >= KEY_LONG_PRESS_MS)
    {
        k->long_pressed = true;
        k->long_fired   = true;
    }
}

void Key_Update(void)
{
    uint32_t now = HAL_GetTick();

    /* Events are one-shot: drop last cycle's before doing anything else. */
    for (uint8_t i = KEY_ID_KEY0; i < KEY_ID_COUNT; ++i)
    {
        keys[i].pressed      = false;
        keys[i].released     = false;
        keys[i].clicked      = false;
        keys[i].long_pressed = false;
    }

    /* Cheap poll: the GPIO is read at most once per KEY_SCAN_MS. */
    if ((uint32_t)(now - last_scan_ms) < KEY_SCAN_MS)
    {
        return;
    }
    last_scan_ms = now;

    for (uint8_t i = KEY_ID_KEY0; i < KEY_ID_COUNT; ++i)
    {
        ScanKey(&keys[i], now);
    }
}

bool Key_IsDown(KeyId id)
{
    KeyState *k = StateOf(id);
    return (k != 0) ? k->stable_down : false;
}

bool Key_WasPressed(KeyId id)
{
    KeyState *k = StateOf(id);
    return (k != 0) ? k->pressed : false;
}

bool Key_WasReleased(KeyId id)
{
    KeyState *k = StateOf(id);
    return (k != 0) ? k->released : false;
}

bool Key_WasClicked(KeyId id)
{
    KeyState *k = StateOf(id);
    return (k != 0) ? k->clicked : false;
}

bool Key_WasLongPressed(KeyId id)
{
    KeyState *k = StateOf(id);
    return (k != 0) ? k->long_pressed : false;
}

uint32_t Key_HoldMs(KeyId id)
{
    KeyState *k = StateOf(id);
    if (k == 0 || !k->stable_down)
    {
        return 0U;
    }
    return (uint32_t)(HAL_GetTick() - k->hold_start_ms);
}

#ifndef HIWONDER_SERVO_H
#define HIWONDER_SERVO_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* Traditional Hiwonder 55 55 protocol, 115200 8N1, through BusLinker TTL.
   Link 0: UART5 PC12/PD2 / ID7 HX-06L; current robot leaves link 1 NULL.
   Legacy second-link support is retained in this generic driver.
   Neither link enables torque or commands motion at boot. */
#define HIWONDER_SERVO_COUNT 2U
#define HIWONDER_SERVO_STALE_MS 1500U
enum
{
    HIWONDER_POS = 0,
    HIWONDER_VOLTAGE,
    HIWONDER_TEMP,
    HIWONDER_LOAD,
    HIWONDER_MODE,
    HIWONDER_FIELD_COUNT
};
typedef enum
{
    HIWONDER_IDLE = 0,
    HIWONDER_MOVE,
    HIWONDER_ENABLE,
    HIWONDER_UNLOAD,
    HIWONDER_STOP,
    HIWONDER_REFRESH,
    HIWONDER_POSITION_MODE
} HiwonderAction;
typedef struct
{
    uint32_t id, online, received, tx_frames, rx_bytes;
    int32_t position;
    uint32_t voltage_mv, temperature_c, loaded, mode, valid;
    uint32_t updated_ms[HIWONDER_FIELD_COUNT];
    uint32_t timeouts, bad_frames, rx_errors, tx_errors;
    int32_t result; /* 1 queued, 2 UART sent; writes have no servo ACK. */
} HiwonderServoStatus;
extern volatile HiwonderServoStatus hiwonder_servo[HIWONDER_SERVO_COUNT];
void HiwonderServo_Init(UART_HandleTypeDef *id7_uart, UART_HandleTypeDef *id8_uart);
void HiwonderServo_Poll(void);
void HiwonderServo_RxCplt(UART_HandleTypeDef *uart);
void HiwonderServo_TxCplt(UART_HandleTypeDef *uart);
void HiwonderServo_UartError(UART_HandleTypeDef *uart);
bool HiwonderServo_OwnsUart(const UART_HandleTypeDef *uart);
/* Result: 1 queued, -1 argument, -2 busy, -3 latched, -7 stale,
   -8 reserved for older voltage-gated firmware, -9 unloaded/wrong mode. */
int32_t HiwonderServo_Request(HiwonderAction action, uint32_t id, uint32_t position,
                              uint32_t duration_ms);
void HiwonderServo_LatchDisable(void);
#endif

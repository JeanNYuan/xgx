#ifndef DEBUG_UART_H
#define DEBUG_UART_H
#include "stm32f4xx_hal.h"

typedef struct {
    uint32_t rx_bytes, rx_errors, valid_commands, crc_errors, tx_dropped;
    uint32_t tx_errors, ack_replays, telemetry_skipped;
} DebugUartStatus;
extern volatile DebugUartStatus debug_uart;
void DebugUart_Init(UART_HandleTypeDef *uart);
void DebugUart_Poll(void);
#endif

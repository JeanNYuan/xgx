#ifndef UART_RX_BUFFER_H
#define UART_RX_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

/* One producer (UART ISR), one consumer (main loop). A uint8_t cursor wraps
 * naturally at 256; one slot stays empty to distinguish full from empty.
 * The consumer takes a head snapshot so a busy UART cannot monopolize a loop.
 * Publish the byte before advancing head; never modify tail in the ISR.
 */
typedef struct
{
    volatile uint8_t bytes[256];
    volatile uint8_t head;
    volatile uint8_t tail;
} UartRxBuffer;

static inline void UartRx_Reset(UartRxBuffer *buffer)
{
    buffer->head = buffer->tail = 0U;
}

static inline void UartRx_Discard(UartRxBuffer *buffer)
{
    buffer->tail = buffer->head;
}

static inline bool UartRx_Push(UartRxBuffer *buffer, uint8_t byte)
{
    const uint8_t next = (uint8_t)(buffer->head + 1U);
    if (next == buffer->tail)
        return false;
    buffer->bytes[buffer->head] = byte;
    buffer->head = next;
    return true;
}

static inline bool UartRx_PopUntil(UartRxBuffer *buffer, uint8_t end, uint8_t *byte)
{
    if (buffer->tail == end)
        return false;
    *byte = buffer->bytes[buffer->tail];
    buffer->tail = (uint8_t)(buffer->tail + 1U);
    return true;
}

#endif

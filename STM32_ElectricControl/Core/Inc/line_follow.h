#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "stm32f4xx_hal.h"

typedef enum
{
    LINE_FOLLOW_IDLE = 0,
    LINE_FOLLOW_WAIT_CHASSIS,
    LINE_FOLLOW_WAIT_STREAM,
    LINE_FOLLOW_TRACKING,
    LINE_FOLLOW_LOST_LINE,
    LINE_FOLLOW_STALE,
    LINE_FOLLOW_CROSS,
    LINE_FOLLOW_STOPPED
} LineFollowState;

typedef struct
{
    LineFollowState state;
    int16_t steer;
    uint8_t seq;
    uint8_t flags;
    uint8_t cross_count;
    uint32_t received_frames; /* Valid STEER frames, including before the first RUN. */
    uint32_t bad_frames;
    uint32_t rx_errors;
    uint32_t tx_errors;
    uint32_t rx_bytes;
    uint32_t run_tx_frames;
} LineFollowStatus;

extern volatile LineFollowStatus line_follow;

void LineFollow_Init(UART_HandleTypeDef *uart);
/* Start a new run after initialization or after completing a crossing task. */
void LineFollow_Start(void);
void LineFollow_Stop(void);
void LineFollow_Update(void);

#endif

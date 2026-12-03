#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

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
    int16_t error_px;   /* 线的像素误差 -320~320，K230 感知量（非控制量） */
    int16_t steer;      /* F407 本地 PID 算出的转向（诊断用），-1000~1000 */
    uint8_t seq;
    uint8_t flags;
    uint8_t cross_count;
    uint32_t received_frames; /* Valid STEER frames, including before the first RUN. */
    uint32_t bad_frames;
    uint32_t rx_errors;
    uint32_t tx_errors;
    uint32_t rx_bytes;
    uint32_t run_tx_frames;
    uint32_t pid_updates;   /* Accepted samples used for tracking. */
    float kp, ki, kd;
    uint32_t pid_dt_ms;     /* Interval used by PID, zero for the first sample. */
    /* Last accepted vision twist before the chassis wheel acceleration ramp. */
    float target_vx_mm_s, target_vy_mm_s, target_omega_rad_s;
    uint32_t last_frame_ms;
    uint32_t command_errors;
} LineFollowStatus;

extern volatile LineFollowStatus line_follow;

bool LineFollow_SetGains(float kp, float ki, float kd);
void LineFollow_RxCplt(UART_HandleTypeDef *uart);
void LineFollow_UartError(UART_HandleTypeDef *uart);
void LineFollow_Init(UART_HandleTypeDef *uart);
/* 只发一次 $RUN 唤醒 K230，不武装底盘控制（上电握手用）。 */
void LineFollow_SendRun(void);
/* Start a new run after initialization or after completing a crossing task. */
void LineFollow_Start(void);
void LineFollow_Pause(void);
void LineFollow_DiscardPausedInput(void);
bool LineFollow_SetSpeed(float mm_s);
void LineFollow_SetSimulated(bool simulated);
void LineFollow_SetSession(uint32_t session);
void LineFollow_Inject(int16_t error_px, uint8_t flags);
void LineFollow_Stop(void);
void LineFollow_Update(void);

#endif

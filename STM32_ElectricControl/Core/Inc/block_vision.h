#ifndef BLOCK_VISION_H
#define BLOCK_VISION_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* USART2 perception + alignment controller. ControlMode owns the route;
 * this module only watches targets or aligns when explicitly authorized.
 * dx -> chassis forward, dy -> axis6 extension. Protocol dy is already
 * corrected once on K230; do not invert it again in the motor driver. */

typedef struct
{
    uint8_t order[4]; /* 如 "RGB"，'?'=未识别 */
    int16_t dx;       /* 画面水平偏差 px，负=物体在左=车前方 */
    int16_t dy;       /* 画面垂直偏差 px */
    int16_t deg_x100; /* 偏角×100 */
    uint8_t aligned;  /* 1=对准可抓 */
    uint8_t state;    /* 1=跟踪 2=目标到达 8=本帧丢失；0/9仅兼容旧协议 */
    uint32_t frames;  /* 有效帧计数 */
    uint32_t bad_frames;
    uint32_t grab_events; /* GRAB_OK 上升沿次数 */
    uint32_t last_frame_ms;
    uint32_t rx_errors;
    uint8_t vision_phase, color;
    uint8_t phase; /* 1=未完成 2=对准完成；整车流程阶段见control_mode.stage */
} BlockVisionStatus;

extern volatile BlockVisionStatus block_vision;

void BlockVision_Init(UART_HandleTypeDef *uart);
void BlockVision_BeginPhase(uint8_t phase, uint8_t target_color, bool actuate, bool simulated);
void BlockVision_SetSession(uint32_t session);
/* Watchers do not move motors. Stage 1 means a target has requested
 * alignment; ControlMode must call StartAlignment after stopping the route. */
void BlockVision_EnableMiddleWatch(uint32_t session);
void BlockVision_EnableRingWatch(uint32_t session, uint8_t color);
void BlockVision_StartAlignment(void);
uint8_t BlockVision_MiddleStage(void); /* 0 watching, 1 aligning, 2 held */
bool BlockVision_Inject(uint8_t phase, uint8_t color, int16_t dx, int16_t dy, int16_t deg,
                        uint8_t aligned, uint8_t state);
/* 在 HAL_UART_RxCpltCallback 里分发物块串口字节 */
void BlockVision_RxCplt(UART_HandleTypeDef *uart);
void BlockVision_UartError(UART_HandleTypeDef *uart);
/* Main loop: parse input, publish watcher events, update authorized alignment. */
void BlockVision_Update(void);
/* 上位机切换：1=启用物块对位(停巡线) 0=退出物块对位 */
void BlockVision_SetEnabled(bool enabled);
bool BlockVision_IsEnabled(void);

#endif

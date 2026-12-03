#ifndef BLOCK_VISION_H
#define BLOCK_VISION_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* 物块 K230 对位视觉：USART2 (PA2/PA3) 收 $BLOCKS 文本帧。
   画面左右 dx -> 车前后 vx（dx<0 物体在左 -> 车前进 +X）
   画面上下 dy -> 龙门架 6 号轴（前后）相对移动
   aligned=1 -> GRAB_OK 事件，停稳等待抓取。 */

/* ★物块对齐独立测试模式（2026-12-01）：
   1 = 上电不跑巡线、直接启用物块视觉；车原地待命，不主动前进，
       只按 $BLOCKS 的 dx/dy 做对位（原地固定调试版）。
       需要上电 60mm/s 自动接近时，把 block_vision.c 的 BLOCK_APPROACH_ENABLE 改 1。
   0 = 原行为：上电巡线，上位机 action 14 才切物块模式。
   单独测物块对齐时保持 1；测完整流程改回 0。 */
#ifndef BLOCK_ONLY_TEST
#define BLOCK_ONLY_TEST 0  /* K230 line following; action 14 still selects block alignment. */
#endif

typedef struct
{
    uint8_t order[4];       /* 如 "RGB"，'?'=未识别 */
    int16_t dx;             /* 画面水平偏差 px，负=物体在左=车前方 */
    int16_t dy;             /* 画面垂直偏差 px */
    int16_t deg_x100;       /* 偏角×100 */
    uint8_t aligned;        /* 1=对准可抓 */
    uint8_t state;          /* 0=OK 8=目标不在画面 9=不足3块 */
    uint32_t frames;        /* 有效帧计数 */
    uint32_t bad_frames;
    uint32_t grab_events;   /* GRAB_OK 上升沿次数 */
    uint32_t last_frame_ms;
    uint32_t rx_errors;
    uint8_t vision_phase, color;
    uint8_t phase;          /* 0=接近中 1=对位中 2=已对准停稳 3=接近超时停车 */
} BlockVisionStatus;

extern volatile BlockVisionStatus block_vision;

void BlockVision_Init(UART_HandleTypeDef *uart);
void BlockVision_BeginPhase(uint8_t phase, uint8_t target_color, bool actuate, bool simulated);
void BlockVision_SetSession(uint32_t session);
/* 上电“第二块/中间块”接近模式：底盘由 main.c 低速直行，不跑巡线；
   物块串口只盯第二块；进中心带后停车，再复用 dx->底盘 / dy->龙门架闭环
   自动对准，对准完成停稳。 */
void BlockVision_EnableMiddleWatch(uint32_t session);
/* 圆环模式：抓完物块后切到找环(phase=4,target=红R)。发 $PHASE 让 K230 进 find_rings，
   圆环进中心带(state=2)后停车+闭环对准，逻辑同物块。 */
void BlockVision_EnableRingWatch(uint32_t session, uint8_t color);
/* 中间块模式阶段：0=接近直行 1=停车后自动对准中 2=已对准停稳 */
uint8_t BlockVision_MiddleStage(void);
bool BlockVision_Inject(uint8_t phase, uint8_t color, int16_t dx, int16_t dy, int16_t deg, uint8_t aligned, uint8_t state);
/* 在 HAL_UART_RxCpltCallback 里分发物块串口字节 */
void BlockVision_RxCplt(UART_HandleTypeDef *uart);
void BlockVision_UartError(UART_HandleTypeDef *uart);
/* 主循环调用：解析缓冲 + 对位闭环（仅巡线未启用时接管） */
void BlockVision_Update(void);
/* 上位机切换：1=启用物块对位(停巡线) 0=退出物块对位 */
void BlockVision_SetEnabled(bool enabled);
bool BlockVision_IsEnabled(void);

#endif


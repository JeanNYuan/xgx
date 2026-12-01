#include "block_vision.h"
#include "chassis.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* ---- 可调参数（现场调这里） ---- */
/* ★上电接近开关（BLOCK_ONLY_TEST=1 时生效）
   0 = 调试版（当前）：上电原地待命，不自己走，只按摄像头 dx/dy 动作
   1 = 上电以 60mm/s 前进直到识别到物块再对位 */
#define BLOCK_APPROACH_ENABLE    0
#define BLOCK_APPROACH_SPEED_MM_S 60.0f  /* 上电前进速度 mm/s（仅 ENABLE=1 生效） */
#define BLOCK_APPROACH_MAX_MS     8000U  /* 超时保护：8s 未识别到物块就停车 */
#define BLOCK_SEEN_STATE_OK       0U     /* K230 state=0：目标工位识别成功 */

#define BLOCK_FRAME_TIMEOUT_MS 500U   /* 超过此时间无帧 -> 停车保护 */
#define BLOCK_VX_GAIN        0.8f     /* dx 像素 -> 车速 mm/s：vx = -dx * GAIN (dx<0前进) */
#define BLOCK_VX_MAX         80.0f    /* 对位车速上限 mm/s（慢速安全） */
#define BLOCK_DX_DEADZONE    6        /* dx 死区 px，小于此认为对准 */
#define BLOCK_DY_DEADZONE    8        /* dy 死区 px */
#define BLOCK_GANTRY_GAIN    2.0f     /* dy 像素 -> 6号轴相对脉冲：pulses = dy * GAIN */
#define BLOCK_GANTRY_MAX     400      /* 单次龙门架相对脉冲上限 */
#define BLOCK_GANTRY_RPM     60U      /* 龙门架 6 号轴速度 */
#define BLOCK_GANTRY_MIN_GAP_MS 200U  /* 两次龙门架指令最小间隔 */
#define BLOCK_ALIGNED_HOLD   3        /* aligned 连续 N 帧才确认 GRAB_OK */

volatile BlockVisionStatus block_vision;

static UART_HandleTypeDef *vision_uart;
static uint8_t rx_byte;
static char line_buf[96];
static uint16_t line_len;
static bool enabled;
static bool approaching;
#if BLOCK_APPROACH_ENABLE
static uint32_t approach_start_ms;
#endif
static bool grab_latched;
static uint32_t aligned_cnt;
static uint32_t last_gantry_ms;
static uint32_t last_active_ms;

static void ArmReceive(void)
{
    (void)HAL_UART_Receive_IT(vision_uart, &rx_byte, 1U);
}

void BlockVision_Init(UART_HandleTypeDef *uart)
{
    vision_uart = uart;
    memset((void *)&block_vision, 0, sizeof(block_vision));
    line_len = 0U;
    enabled = false;
    approaching = false;
#if BLOCK_APPROACH_ENABLE
    approach_start_ms = 0U;
#endif
    grab_latched = false;
    aligned_cnt = 0U;
    last_gantry_ms = 0U;
    last_active_ms = 0U;
    ArmReceive();
}

void BlockVision_SetEnabled(bool on)
{
    enabled = on;
    grab_latched = false;
    aligned_cnt = 0U;
#if BLOCK_APPROACH_ENABLE
    approaching = (on && BLOCK_ONLY_TEST);
    approach_start_ms = HAL_GetTick();
#else
    approaching = false;              /* 调试：不主动前进 */
#endif
    block_vision.phase = approaching ? 0U : 1U;
    if (!on || !approaching)
    {
        Chassis_Stop();               /* 原地待命，只听摄像头 */
    }
}

bool BlockVision_IsEnabled(void)
{
    return enabled;
}

/* 解析一行 $BLOCKS,... */
static void ParseLine(const char *line, uint32_t now)
{
    char order[8];
    int dx, dy, deg, aligned, state;
    if (strncmp(line, "$BLOCKS,", 8U) != 0)
    {
        ++block_vision.bad_frames;
        return;
    }
    /* order,dx,dy,deg_x100,aligned,state */
    if (sscanf(line + 8U, "%7[^,],%d,%d,%d,%d,%d",
               order, &dx, &dy, &deg, &aligned, &state) != 6)
    {
        ++block_vision.bad_frames;
        return;
    }
    strncpy((char *)block_vision.order, order, 3U);
    block_vision.order[3] = '\0';
    block_vision.dx = (int16_t)dx;
    block_vision.dy = (int16_t)dy;
    block_vision.deg_x100 = (int16_t)deg;
    block_vision.aligned = (uint8_t)aligned;
    block_vision.state = (uint8_t)state;
    ++block_vision.frames;
    block_vision.last_frame_ms = now;
    last_active_ms = now;
}

void BlockVision_RxCplt(UART_HandleTypeDef *uart)
{
    if (uart != vision_uart || HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        return;
    }
    uint8_t b = rx_byte;
    if (b == '\n' || b == '\r')
    {
        if (line_len > 0U)
        {
            line_buf[line_len] = '\0';
            ParseLine(line_buf, HAL_GetTick());
            line_len = 0U;
        }
    }
    else if (line_len + 1U < sizeof(line_buf))
    {
        line_buf[line_len++] = (char)b;
    }
    else
    {
        line_len = 0U;   /* 行溢出，丢弃 */
        ++block_vision.bad_frames;
    }
    ArmReceive();
}

void BlockVision_Update(void)
{
    if (!enabled)
    {
        return;
    }
    uint32_t now = HAL_GetTick();

#if !BLOCK_ONLY_TEST
    /* 巡线模式下不接管（分时复用） */
    if (robot_can.vision_enabled)
    {
        return;
    }
#endif

#if BLOCK_APPROACH_ENABLE
    /* ★上电接近：60mm/s 匀速前进，直到 $BLOCKS state=0（识别到目标物块）。
       识别成功后停一拍，下一帧起由 dx/dy 对位环接管。 */
    if (approaching)
    {
        bool seen = (block_vision.frames > 0U &&
                     block_vision.state == BLOCK_SEEN_STATE_OK);
        if (seen)
        {
            approaching = false;
            block_vision.phase = 1U;
            Chassis_Stop();
        }
        else if (now - approach_start_ms > BLOCK_APPROACH_MAX_MS)
        {
            /* 保护：相机没认出物块也不能一直往前冲 */
            approaching = false;
            block_vision.phase = 3U;
            Chassis_Stop();
            return;
        }
        else
        {
            ChassisVelocity approach = {BLOCK_APPROACH_SPEED_MM_S, 0.0f, 0.0f};
            Chassis_SetVelocity(&approach);
            return;
        }
    }
#endif

    /* 帧超时保护：停车 */
    if (block_vision.frames == 0U || now - last_active_ms > BLOCK_FRAME_TIMEOUT_MS)
    {
        Chassis_Stop();
        return;
    }

    /* GRAB_OK 上升沿：连续 N 帧 aligned */
    if (block_vision.aligned && block_vision.state == 0U)
    {
        if (aligned_cnt < 0xFFFFU) { ++aligned_cnt; }
        if (aligned_cnt >= BLOCK_ALIGNED_HOLD && !grab_latched)
        {
            grab_latched = true;
            block_vision.phase = 2U;
            ++block_vision.grab_events;
            Chassis_Stop();
        }
    }
    else
    {
        aligned_cnt = 0U;
        grab_latched = false;
    }

    if (grab_latched)
    {
        Chassis_Stop();   /* 对准后停稳，等抓取 */
        return;
    }

    /* dx -> 车前后：dx<0(物体在左) -> vx>0 前进 */
    float vx = 0.0f;
    if (block_vision.dx < -BLOCK_DX_DEADZONE || block_vision.dx > BLOCK_DX_DEADZONE)
    {
        vx = -(float)block_vision.dx * BLOCK_VX_GAIN;
        if (vx > BLOCK_VX_MAX) vx = BLOCK_VX_MAX;
        if (vx < -BLOCK_VX_MAX) vx = -BLOCK_VX_MAX;
    }
    ChassisVelocity velocity = {vx, 0.0f, 0.0f};
    Chassis_SetVelocity(&velocity);

    /* dy -> 龙门架 6 号轴（前后）相对移动 */
    if ((block_vision.dy < -BLOCK_DY_DEADZONE || block_vision.dy > BLOCK_DY_DEADZONE) &&
        now - last_gantry_ms >= BLOCK_GANTRY_MIN_GAP_MS)
    {
        int32_t pulses = (int32_t)block_vision.dy * BLOCK_GANTRY_GAIN;
        if (pulses > BLOCK_GANTRY_MAX) pulses = BLOCK_GANTRY_MAX;
        if (pulses < -BLOCK_GANTRY_MAX) pulses = -BLOCK_GANTRY_MAX;
        /* dy>0(物体在画面下方) -> 龙门架往回移；符号可现场翻。
           用 0x00 增量点动（相对上次目标）：实测 0x02「相对当前位置」在 5/6 号
           驱动上不按预期移动，0x00 已验证可用。 */
        if (Zdt42_Request(ZDT42_MOVE_INCREMENT, 6U, (int32_t)BLOCK_GANTRY_RPM,
                          pulses, 100U))
        {
            last_gantry_ms = now;
        }
    }
}

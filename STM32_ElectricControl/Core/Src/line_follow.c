#include "line_follow.h"
#include "chassis.h"
#include "zdt42_can.h"
#include <string.h>

#define STEER_FRAME_SIZE 9U
#define STEER_CMD 0x22U
#define STEER_LIMIT 1000
#define CROSS_FLAG 0x01U
#define LINE_LOST_FLAG 0x02U
#define STREAM_TIMEOUT_MS 400U   /* 放宽到 400ms：单帧抖动不再误判断流，车保持上一帧速度继续走 */
#define STALL_STOP_MS    2000U   /* 连续 2s 无有效帧才真停车，避免失控 */
#define RUN_RETRY_MS 500U
#define LINE_SPEED_MM_S 240.0f   /* 前进速度 240 mm/s（约 76 RPM/轮）。360 实测不行后回退 */

/* omega 一阶低通：抑制 steer 帧间跳变导致的轮速猛冲。
   alpha 越大跟随越快（1.0 = 不滤波）。0.35 约 2~3 帧时间常数。 */
#define OMEGA_FILTER_ALPHA  0.35f

/* ---- 十字处理流程：停车 → 等 1s → 直行 500mm → 恢复循线 ---- */
#define CROSS_WAIT_MS     1000U     /* 检测到十字后停车等待 */
#define CROSS_DRIVE_MM    500.0f    /* 直行距离，用轮速反馈积分计量 */
#define CROSS_DRIVE_SPEED 180.0f    /* 直行速度 mm/s（比循线略慢，稳） */
#define CROSS_TIMEOUT_MS  8000U     /* 流程兜底超时，防卡死 */

/* ---- 动态减速：大偏差降速，给控制器更多反应时间（开源共识） ----
   偏差小全速 240，偏差大降到 TURN_MIN_SPEED。按 steer 的绝对值比例。 */
#define TURN_MIN_SPEED    140.0f    /* 满舵时的最低速度 mm/s */
#define TURN_SPEED_START  300       /* steer 超过此值开始减速 */

volatile LineFollowStatus line_follow;

static UART_HandleTypeDef *vision_uart;
static uint8_t uart_byte;
static volatile uint8_t rx_ring[256];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static uint32_t handled_rx_errors;

static uint8_t frame[10]; /* Nine-byte STEER or ten-byte CROSS with CRLF. */
static uint8_t frame_size;
static bool armed;
static bool run_sent;
static bool stream_seen;
static bool fresh_sample;
static uint32_t last_run_ms;
static uint32_t last_steer_ms;
static float omega_filtered;   /* 一阶低通后的转向角速度 rad/s */

/* 十字流程状态：0=不在十字流程，1=停车等待，2=直行中 */
static uint8_t cross_phase;
static uint32_t cross_phase_ms;

static void ArmReceive(void)
{
    (void)HAL_UART_Receive_IT(vision_uart, &uart_byte, 1U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != vision_uart || HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        return;
    }
    ++line_follow.rx_bytes;
    uint8_t next = (uint8_t)(rx_head + 1U);
    if (next == rx_tail)
    {
        ++line_follow.rx_errors;
    }
    else
    {
        rx_ring[rx_head] = uart_byte;
        rx_head = next;
    }
    ArmReceive();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == vision_uart)
    {
        ++line_follow.rx_errors;
    }
}

static bool SendText(const char *text)
{
    if (HAL_UART_Transmit(vision_uart, (const uint8_t *)text, (uint16_t)strlen(text), 5U) == HAL_OK)
    {
        return true;
    }
    ++line_follow.tx_errors;
    return false;
}

/* Hold 只切状态、不再急停：
   - 帧间短暂丢帧/丢线时保留 chassis target，车按上一帧 steer 继续走，不再"卡一卡"；
   - 真正的停机只在 LineFollow_Stop / KEY0 急停 / 长时失联兜底时做。 */
static void Hold(LineFollowState state)
{
    line_follow.state = state;
}

/* 十字事件：启动"停车→等1s→直行500mm→恢复循线"流程。
   只在没在流程中时触发，避免重复十字事件打断当前流程。 */
static void OnCross(void)
{
    ++line_follow.cross_count;
    (void)SendText("$XACK\n");   /* 诊断：回确认给 K230 写日志，验证十字链路 */
    if (cross_phase == 0U && armed)
    {
        cross_phase = 1U;
        cross_phase_ms = HAL_GetTick();
        Chassis_Stop();
        (void)Zdt42_StopAllFast();
        omega_filtered = 0.0f;
        line_follow.state = LINE_FOLLOW_CROSS;
    }
}

static uint8_t FrameCrc(const uint8_t *bytes, uint8_t size)
{
    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < size; ++i)
    {
        crc ^= bytes[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80U) != 0U ? 0x07U : 0U));
        }
    }
    return crc;
}

static void OnSteer(uint32_t now)
{
    uint16_t word = (uint16_t)((uint16_t)frame[5] | ((uint16_t)frame[6] << 8));
    int32_t steer = (word >= 0x8000U) ? (int32_t)word - 65536 : (int32_t)word;
    if (steer < -STEER_LIMIT || steer > STEER_LIMIT)
    {
        ++line_follow.bad_frames;
        return;
    }
    ++line_follow.received_frames;
    if (!armed && (line_follow.state != LINE_FOLLOW_CROSS || (frame[7] & CROSS_FLAG) == 0U))
    {
        return;
    }

    line_follow.steer = (int16_t)steer;
    line_follow.seq = frame[4];
    line_follow.flags = frame[7];
    if (!run_sent)
    {
        return;
    }
    if ((frame[7] & CROSS_FLAG) != 0U)
    {
        OnCross();   /* 只计数，忽略十字 */
    }
    if (armed)
    {
        /* 带不带十字标志都照常刷新流状态，避免误判断流停机 */
        last_steer_ms = now;
        stream_seen = true;
        fresh_sample = true;
    }
}

static void Consume(uint8_t count)
{
    frame_size -= count;
    memmove(frame, frame + count, frame_size);
}

static void ParseByte(uint8_t byte, uint32_t now)
{
    static const char cross_prefix[] = "$CROSS,";
    const uint8_t prefix_size = sizeof(cross_prefix) - 1U;
    frame[frame_size++] = byte;
    while (frame_size != 0U)
    {
        if (frame[0] == 0xAAU)
        {
            if ((frame_size >= 2U && frame[1] != 0x55U) || (frame_size >= 3U && frame[2] != 3U))
            {
                ++line_follow.bad_frames;
            }
            else if (frame_size < STEER_FRAME_SIZE)
            {
                return;
            }
            else if (FrameCrc(&frame[2], 6U) == frame[8])
            {
                if (frame[3] == STEER_CMD)
                {
                    OnSteer(now);
                }
                Consume(STEER_FRAME_SIZE);
                continue;
            }
            else
            {
                ++line_follow.bad_frames;
            }
        }
        else if (frame[0] == '$')
        {
            uint8_t compare_size = (frame_size < prefix_size) ? frame_size : prefix_size;
            if (memcmp(frame, cross_prefix, compare_size) == 0)
            {
                if (frame_size <= prefix_size)
                {
                    return;
                }
                if (frame[prefix_size] >= '0' && frame[prefix_size] <= '9')
                {
                    if (frame_size == prefix_size + 1U ||
                        (frame_size == prefix_size + 2U && frame[prefix_size + 1U] == '\r'))
                    {
                        return;
                    }
                    uint8_t line_size = prefix_size + 2U;
                    if (frame[prefix_size + 1U] == '\r')
                    {
                        ++line_size;
                    }
                    if (frame[line_size - 1U] == '\n')
                    {
                        /* 每个十字都触发流程：去掉 cross_count==0 的历史限制。
                           流程期间(cross_phase!=0)由 OnCross 自己去重。 */
                        if (run_sent && armed)
                        {
                            OnCross();   /* 自己累加 cross_count，不依赖 K230 的序号 */
                        }
                        Consume(line_size);
                        continue;
                    }
                }
                ++line_follow.bad_frames;
            }
        }
        Consume(1U);
    }
}

void LineFollow_Init(UART_HandleTypeDef *uart)
{
    vision_uart = uart;
    ArmReceive();
}

void LineFollow_Start(void)
{
    if (line_follow.state == LINE_FOLLOW_STOPPED)
    {
        return;
    }

    Chassis_Stop();
    armed = true;
    run_sent = false;
    stream_seen = false;
    fresh_sample = false;
    last_run_ms = HAL_GetTick() - RUN_RETRY_MS;
    frame_size = 0U;
    rx_tail = rx_head;
    handled_rx_errors = line_follow.rx_errors;
    line_follow.steer = 0;
    line_follow.seq = 0U;
    line_follow.flags = 0U;
    line_follow.cross_count = 0U;
    cross_phase = 0U;        /* 清掉十字流程状态 */
    omega_filtered = 0.0f;   /* 重启时清掉滤波状态，避免残留旧转向 */
    line_follow.state = LINE_FOLLOW_WAIT_STREAM;
}

void LineFollow_Stop(void)
{
    if (line_follow.state != LINE_FOLLOW_STOPPED)
    {
        armed = false;
        Chassis_Stop();
        line_follow.state = LINE_FOLLOW_STOPPED;
        (void)SendText("$STOP\n");
    }
}

void LineFollow_Update(void)
{
    if (vision_uart->RxState == HAL_UART_STATE_READY)
    {
        ArmReceive();
    }
    uint32_t rx_errors = line_follow.rx_errors;
    if (rx_errors != handled_rx_errors)
    {
        handled_rx_errors = rx_errors;
        frame_size = 0U;
        rx_tail = rx_head;
        fresh_sample = false;
    }
    const uint32_t now = HAL_GetTick();
    const uint8_t rx_end = rx_head;
    while (rx_tail != rx_end)
    {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (uint8_t)(rx_tail + 1U);
        ParseByte(byte, now);
    }
    if (!armed)
    {
        return;
    }

    /* ---- 十字流程：停车 → 等 1s → 直行 500mm → 恢复循线 ----
       流程期间不处理 STEER、不下发循线速度，独占底盘控制权。 */
    if (cross_phase != 0U)
    {
        const uint32_t elapsed = now - cross_phase_ms;
        if (cross_phase == 1U)   /* 停车等待 */
        {
            Chassis_Stop();      /* 每帧兜底清轮速，确保彻底停住 */
            if (elapsed >= CROSS_WAIT_MS)
            {
                cross_phase = 2U;
                cross_phase_ms = now;
                Chassis_ResetOdo();
                omega_filtered = 0.0f;
            }
        }
        else if (cross_phase == 2U)   /* 直行到 500mm */
        {
            ChassisVelocity straight = {CROSS_DRIVE_SPEED, 0.0f, 0.0f};
            Chassis_SetVelocity(&straight);
            if (Chassis_GetOdoMm() >= CROSS_DRIVE_MM || elapsed >= CROSS_TIMEOUT_MS)
            {
                cross_phase = 0U;          /* 恢复循线 */
                omega_filtered = 0.0f;
                stream_seen = false;       /* 下一帧 STEER 重新计时，防误判断流 */
                fresh_sample = false;
                line_follow.state = LINE_FOLLOW_WAIT_STREAM;
            }
        }
        return;   /* 流程期间不碰 $RUN / STEER / 循线速度 */
    }

    /* K230 上电比 F407 慢：上电瞬间发出去的 $RUN 会丢在串口线上。
       收到第一帧有效 STEER 流（stream_seen）之前，按 RUN_RETRY_MS 周期
       反复发 $RUN，直到 K230 真正回应。K230 侧对重复 $RUN 是忽略处理，
       不会重置识别状态，所以重发是安全的。 */
    /* 每 RUN_RETRY_MS 无条件重发 $RUN：K230 侧"已在运行，忽略"，重复
       完全安全。这样即使某帧 $RUN 丢了、或 K230 刚重启，也能自动续上，
       不会停在待命态。 */
    if (now - last_run_ms >= RUN_RETRY_MS)
    {
        last_run_ms = now;
        if (SendText("$RUN\n"))
        {
            run_sent = true;
            ++line_follow.run_tx_frames;
        }
    }
    if (!fresh_sample || line_follow.rx_errors != handled_rx_errors ||
        now - last_steer_ms >= STREAM_TIMEOUT_MS)
    {
        /* 短时丢帧：只切 STALE 状态，不停车 —— chassis target 保留上一帧
           steer，车继续走。K230 20ms 一帧，几帧抖动属正常。 */
        Hold(LINE_FOLLOW_STALE);
        /* 连续 STALL_STOP_MS 无帧：真失联/重启，停车并重新轮询 $RUN 唤醒。 */
        if (stream_seen && armed && now - last_steer_ms >= STALL_STOP_MS)
        {
            stream_seen = false;
            Chassis_Stop();
            (void)Zdt42_StopAllFast();
        }
    }
    else if (!Chassis_IsReady())
    {
        Hold(LINE_FOLLOW_WAIT_CHASSIS);
    }
    else
    {
        /* 丢线也照常把 steer 送给 chassis，不停车：
           K230 侧前几帧保持最后误差按原角度走，之后 steer 归零自动直行。 */
        /* K230 算好的 steer → omega（满量程 1 rad/s，车体系取反号），
           再经一阶低通平滑，避免帧间跳变让轮速猛冲。 */
        const float omega_target = -(float)line_follow.steer / 1000.0f;
        omega_filtered += OMEGA_FILTER_ALPHA * (omega_target - omega_filtered);

        /* 动态减速：|steer| 越大速度越低，线性插值到 TURN_MIN_SPEED */
        float speed = LINE_SPEED_MM_S;
        const int16_t abs_steer = line_follow.steer < 0 ? (int16_t)-line_follow.steer : line_follow.steer;
        if (abs_steer > TURN_SPEED_START)
        {
            const float t = (float)(abs_steer - TURN_SPEED_START) /
                            (float)(1000 - TURN_SPEED_START);
            speed = LINE_SPEED_MM_S - t * (LINE_SPEED_MM_S - TURN_MIN_SPEED);
            if (speed < TURN_MIN_SPEED)
            {
                speed = TURN_MIN_SPEED;
            }
        }
        ChassisVelocity velocity = {speed, 0.0f, omega_filtered};
        Chassis_SetVelocity(&velocity);
        line_follow.state = ((line_follow.flags & LINE_LOST_FLAG) != 0U)
                            ? LINE_FOLLOW_LOST_LINE : LINE_FOLLOW_TRACKING;
    }
}

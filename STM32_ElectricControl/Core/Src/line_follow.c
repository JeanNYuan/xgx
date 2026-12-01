#include "line_follow.h"
#include "chassis.h"
#include "pid.h"
#include "zdt42_can.h"
#include <string.h>
#include <math.h>

#define STEER_FRAME_SIZE 9U
#define STEER_CMD 0x22U
#define STEER_LIMIT 1000
#define CROSS_FLAG 0x01U
#define LINE_LOST_FLAG 0x02U
#define STREAM_TIMEOUT_MS 400U   /* 放宽到 400ms：单帧抖动不再误判断流，车保持上一帧速度继续走 */
#define STALL_STOP_MS    2000U   /* 连续 2s 无有效帧才真停车，避免失控 */
#define RUN_RETRY_MS 500U
#define LINE_SPEED_MM_S 360.0f   /* 前进速度 360 mm/s（实测极限，400/500偏快） */

/* Normalize the pixel error to +/-1. The output is yaw rate in rad/s. */
#define ERROR_PX_NORM      320.0f
#define OMEGA_MAX          1.8f
#define LINE_FOLLOW_KP     1.8f
#define LINE_FOLLOW_KI     0.0f       /* Enable after tuning P and D on the car. */
#define LINE_FOLLOW_KD     0.018f     /* 0.9 per sample at the nominal 20 ms period. */
#define NOMINAL_SAMPLE_S   0.020f
#define OMEGA_FILTER_S     0.037f     /* Gives alpha about 0.35 at 20 ms. */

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
static bool valid_sample;
static bool sample_pending;
static uint32_t last_run_ms;
static uint32_t last_steer_ms;
static uint32_t last_pid_ms;
static float omega_filtered;
static PIDController steering_pid = {
    .kp = LINE_FOLLOW_KP,
    .ki = LINE_FOLLOW_KI,
    .kd = LINE_FOLLOW_KD,
    .output_min = -OMEGA_MAX,
    .output_max = OMEGA_MAX
};

static void ResetSteering(void)
{
    PID_Reset(&steering_pid);
    omega_filtered = 0.0f;
    line_follow.pid_dt_ms = 0U;
}

bool LineFollow_SetGains(float kp, float ki, float kd)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || kp < 0.0f || ki < 0.0f || kd < 0.0f)
    {
        return false;
    }
    steering_pid.kp = kp;
    steering_pid.ki = ki;
    steering_pid.kd = kd;
    line_follow.kp = kp;
    line_follow.ki = ki;
    line_follow.kd = kd;
    ResetSteering();
    return true;
}

static void ArmReceive(void)
{
    (void)HAL_UART_Receive_IT(vision_uart, &uart_byte, 1U);
}

void LineFollow_RxCplt(UART_HandleTypeDef *uart)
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

void LineFollow_UartError(UART_HandleTypeDef *uart)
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

/* Keep the last chassis target during a short interruption. */
static void Hold(LineFollowState state)
{
    if (line_follow.state != state)
    {
        ResetSteering();
        line_follow.state = state;
    }
}

/* 十字事件：完全忽略，只计数，不做任何操作。
   K230 已设 IGNORE_CROSS=True 不发 $CROSS；这里即使收到残留帧也只计数。 */
static void OnCross(void)
{
    ++line_follow.cross_count;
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
    /* ★0x22 现在是感知量：线的像素误差 error_px(-320~320)，不是 steer。 */
    uint16_t word = (uint16_t)((uint16_t)frame[5] | ((uint16_t)frame[6] << 8));
    int32_t error_px = (word >= 0x8000U) ? (int32_t)word - 65536 : (int32_t)word;
    if (error_px < -(int32_t)ERROR_PX_NORM || error_px > (int32_t)ERROR_PX_NORM)
    {
        ++line_follow.bad_frames;
        return;
    }
    ++line_follow.received_frames;
    if (!armed && (line_follow.state != LINE_FOLLOW_CROSS || (frame[7] & CROSS_FLAG) == 0U))
    {
        return;
    }

    line_follow.error_px = (int16_t)error_px;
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
        valid_sample = true;
        sample_pending = true;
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
                        if (run_sent && armed)
                        {
                            OnCross();   /* 只计数，不做任何操作 */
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
    (void)LineFollow_SetGains(LINE_FOLLOW_KP, LINE_FOLLOW_KI, LINE_FOLLOW_KD);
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
    valid_sample = false;
    sample_pending = false;
    last_run_ms = HAL_GetTick() - RUN_RETRY_MS;
    frame_size = 0U;
    rx_tail = rx_head;
    handled_rx_errors = line_follow.rx_errors;
    line_follow.steer = 0;
    line_follow.seq = 0U;
    line_follow.flags = 0U;
    line_follow.cross_count = 0U;
    line_follow.target_vx_mm_s = 0.0f;
    line_follow.target_vy_mm_s = 0.0f;
    line_follow.target_omega_rad_s = 0.0f;
    ResetSteering();
    line_follow.state = LINE_FOLLOW_WAIT_STREAM;
}

void LineFollow_Stop(void)
{
    if (line_follow.state != LINE_FOLLOW_STOPPED)
    {
        armed = false;
        ResetSteering();
        line_follow.steer = 0;
        Chassis_Stop();
        line_follow.target_vx_mm_s = 0.0f;
        line_follow.target_vy_mm_s = 0.0f;
        line_follow.target_omega_rad_s = 0.0f;
        line_follow.state = LINE_FOLLOW_STOPPED;
        (void)SendText("$STOP\n");
    }
}

static void ApplySteeringSample(void)
{
    if ((line_follow.flags & LINE_LOST_FLAG) != 0U)
    {
        ResetSteering();
        line_follow.state = LINE_FOLLOW_LOST_LINE;
    }
    else
    {
        uint32_t interval_ms = last_steer_ms - last_pid_ms;
        if (interval_ms >= STREAM_TIMEOUT_MS)
        {
            ResetSteering();
        }
        if (steering_pid.has_previous && interval_ms == 0U)
        {
            return;
        }

        const float dt_s = steering_pid.has_previous ? (float)interval_ms * 0.001f : 0.0f;
        const float filter_dt_s = steering_pid.has_previous ? dt_s : NOMINAL_SAMPLE_S;
        /* A line on the right needs negative yaw in the chassis frame. */
        const float error = -(float)line_follow.error_px / ERROR_PX_NORM;
        const float omega = PID_Update(&steering_pid, error, dt_s);
        omega_filtered += filter_dt_s / (OMEGA_FILTER_S + filter_dt_s) * (omega - omega_filtered);
        last_pid_ms = last_steer_ms;
        line_follow.pid_dt_ms = dt_s > 0.0f ? interval_ms : 0U;
        ++line_follow.pid_updates;
        line_follow.state = LINE_FOLLOW_TRACKING;
    }

    line_follow.steer = (int16_t)(omega_filtered / OMEGA_MAX * (float)STEER_LIMIT);
    /* Body twist = forward translation + PID clockwise/counter-clockwise yaw.
       Keep vx independent of steering, with no sideways (vy) correction.
       The chassis mixes both wheel vectors and ramps them continuously. */
    const ChassisVelocity velocity = {LINE_SPEED_MM_S, 0.0f, omega_filtered};
    if (Chassis_SetVelocity(&velocity))
    {
        line_follow.target_vx_mm_s = velocity.vx;
        line_follow.target_vy_mm_s = velocity.vy;
        line_follow.target_omega_rad_s = velocity.omega;
    }
    else
    {
        ++line_follow.command_errors;
        Chassis_Stop();
        line_follow.target_vx_mm_s = 0.0f;
        line_follow.target_vy_mm_s = 0.0f;
        line_follow.target_omega_rad_s = 0.0f;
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
        valid_sample = false;
        sample_pending = false;
        ResetSteering();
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
    if (!valid_sample || line_follow.rx_errors != handled_rx_errors ||
        now - last_steer_ms >= STREAM_TIMEOUT_MS)
    {
        /* 短时丢帧：只切 STALE 状态，不停车 —— chassis target 保留上一帧
           steer，车继续走。K230 20ms 一帧，几帧抖动属正常。 */
        Hold(LINE_FOLLOW_STALE);
        /* 连续 STALL_STOP_MS 无帧：真失联/重启，停车并重新轮询 $RUN 唤醒。 */
        if (stream_seen && armed && now - last_steer_ms >= STALL_STOP_MS)
        {
            stream_seen = false;
            line_follow.steer = 0;
            Chassis_Stop();
            line_follow.target_vx_mm_s = 0.0f;
            line_follow.target_vy_mm_s = 0.0f;
            line_follow.target_omega_rad_s = 0.0f;
            (void)Zdt42_StopAllFast();
        }
    }
    else if (!Chassis_IsReady())
    {
        Hold(LINE_FOLLOW_WAIT_CHASSIS);
    }
    else if (sample_pending)
    {
        sample_pending = false;
        ApplySteeringSample();
    }
}

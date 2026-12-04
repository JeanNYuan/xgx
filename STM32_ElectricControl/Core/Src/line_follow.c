#include "line_follow.h"
#include "uart_rx_buffer.h"
#include "chassis.h"
#include "pid.h"
#include "robot_config.h"
#include "mission.h"
#include <stdio.h>
#include "zdt42_can.h"
#include <string.h>
#include <math.h>

#define STEER_FRAME_SIZE 9U
#define STEER_CMD 0x22U
#define STEER_LIMIT 1000
#define CROSS_FLAG 0x01U
#define LINE_LOST_FLAG 0x02U
volatile LineFollowStatus line_follow;

static UART_HandleTypeDef *vision_uart;
static uint8_t uart_byte;
static UartRxBuffer rx;
static uint32_t handled_rx_errors;

typedef struct
{
    bool simulated;
    uint32_t session;
    uint8_t frame[64]; /* Binary error telemetry or a text ring event. */
    uint8_t size;
} LineInput;

typedef struct
{
    bool armed, run_sent, stream_seen, valid_sample, sample_pending;
    uint32_t last_run_ms, last_steer_ms, last_pid_ms;
    float speed, omega_filtered;
} LineControl;

static LineInput input;
static LineControl control = {.speed = LINE_SPEED_MM_S};
static PIDController steering_pid = {.kp = LINE_FOLLOW_KP,
                                     .ki = LINE_FOLLOW_KI,
                                     .kd = LINE_FOLLOW_KD,
                                     .output_min = -OMEGA_MAX,
                                     .output_max = OMEGA_MAX};

static void ResetSteering(void)
{
    PID_Reset(&steering_pid);
    control.omega_filtered = 0.0f;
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
    if (vision_uart && vision_uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(vision_uart, &uart_byte, 1U);
}

void LineFollow_RxCplt(UART_HandleTypeDef *uart)
{
    if (uart != vision_uart || HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        return;
    }
    ++line_follow.rx_bytes;
    if (!UartRx_Push(&rx, uart_byte))
        ++line_follow.rx_errors;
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
    if (vision_uart && HAL_UART_Transmit(vision_uart, (const uint8_t *)text, (uint16_t)strlen(text), 5U) == HAL_OK)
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

/* Cross event: cross detection abandoned (2026-12-03). K230 no longer
   reports $CROSS/flags.bit0; this only counts if a stale frame has it and
   NEVER stops the chassis. Kept for protocol compatibility. */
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
    uint16_t word = (uint16_t)((uint16_t)input.frame[5] | ((uint16_t)input.frame[6] << 8));
    int32_t error_px = (word >= 0x8000U) ? (int32_t)word - 65536 : (int32_t)word;
    if (error_px < -(int32_t)ERROR_PX_NORM || error_px > (int32_t)ERROR_PX_NORM)
    {
        ++line_follow.bad_frames;
        return;
    }
    ++line_follow.received_frames;
    /* Passive diagnostics are refreshed even when motion is paused. */
    line_follow.error_px = (int16_t)error_px;
    line_follow.seq = input.frame[4];
    line_follow.flags = input.frame[7];
    line_follow.last_frame_ms = now;
    if (!control.armed && (line_follow.state != LINE_FOLLOW_CROSS || (input.frame[7] & CROSS_FLAG) == 0U))
    {
        return;
    }

    if (!control.run_sent)
    {
        return;
    }
    if ((input.frame[7] & CROSS_FLAG) != 0U)
    {
        OnCross(); /* 只计数，忽略十字 */
    }
    if (control.armed)
    {
        /* 带不带十字标志都照常刷新流状态，避免误判断流停机 */
        control.last_steer_ms = now;
        line_follow.last_frame_ms = now;
        control.stream_seen = true;
        control.valid_sample = true;
        control.sample_pending = true;
    }
}

static void Consume(uint8_t count)
{
    input.size -= count;
    memmove(input.frame, input.frame + count, input.size);
}

static void ParseByte(uint8_t byte, uint32_t now)
{
    if (input.size >= sizeof(input.frame))
    {
        input.size = 0;
        ++line_follow.bad_frames;
    }
    input.frame[input.size++] = byte;
    while (input.size)
    {
        if (input.frame[0] == 0xAAU)
        {
            if ((input.size >= 2 && input.frame[1] != 0x55) || (input.size >= 3 && input.frame[2] != 3))
            {
                Consume(1);
                continue;
            }
            if (input.size < STEER_FRAME_SIZE)
                return;
            if (FrameCrc(input.frame + 2, 6) == input.frame[8])
            {
                if (input.frame[3] == STEER_CMD && !input.simulated)
                    OnSteer(now);
                Consume(STEER_FRAME_SIZE);
                continue;
            }
            ++line_follow.bad_frames;
            Consume(1);
            continue;
        }
        if (input.frame[0] == '$')
        {
            if (byte != '\n')
                return;
            char text[65];
            memcpy(text, input.frame, input.size);
            text[input.size] = 0;
            unsigned id, session;
            char color;
            int used = 0;
            if (((input.session &&
                  sscanf(text, "$RING,%u,%u,%c%n", &session, &id, &color, &used) == 3 &&
                  session == input.session) ||
                 (!input.session && sscanf(text, "$RING,%u,%c%n", &id, &color, &used) == 2)) &&
                id <= 65535U && (color == 'R' || color == 'G' || color == 'B') &&
                (strcmp(text + used, "\n") == 0 || strcmp(text + used, "\r\n") == 0))
            {
                if (control.armed && control.run_sent && !input.simulated)
                    Mission_OnRing((uint16_t)id, (uint8_t)color);
            }
            else if (strncmp(text, "$CROSS,", 7) == 0)
            {
                if (control.armed && control.run_sent)
                    OnCross();
            }
            else
                ++line_follow.bad_frames;
            input.size = 0;
            return;
        }
        Consume(1);
    }
}

void LineFollow_Init(UART_HandleTypeDef *uart)
{
    vision_uart = uart;
    (void)LineFollow_SetGains(LINE_FOLLOW_KP, LINE_FOLLOW_KI, LINE_FOLLOW_KD);
    ArmReceive();
}

static bool SendRun(void)
{
    if (!vision_uart || input.simulated)
        return false;
    char command[32];
    if (input.session)
        (void)snprintf(command, sizeof(command), "$RUN,%lu\n", (unsigned long)input.session);
    else
        (void)snprintf(command, sizeof(command), "$RUN\n");
    if (!SendText(command))
        return false;
    ++line_follow.run_tx_frames;
    return true;
}

void LineFollow_SendRun(void)
{
    (void)SendRun();
}

void LineFollow_Start(void)
{
    if (line_follow.state == LINE_FOLLOW_STOPPED)
    {
        return;
    }

    Chassis_Stop();
    control.armed = true;
    control.run_sent = input.simulated;
    control.stream_seen = false;
    control.valid_sample = false;
    control.sample_pending = false;
    control.last_run_ms = HAL_GetTick() - RUN_RETRY_MS;
    input.size = 0U;
    UartRx_Discard(&rx);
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
        control.armed = false;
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
        uint32_t interval_ms = control.last_steer_ms - control.last_pid_ms;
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
        control.omega_filtered += filter_dt_s / (OMEGA_FILTER_S + filter_dt_s) * (omega - control.omega_filtered);
        control.last_pid_ms = control.last_steer_ms;
        line_follow.pid_dt_ms = dt_s > 0.0f ? interval_ms : 0U;
        ++line_follow.pid_updates;
        line_follow.state = LINE_FOLLOW_TRACKING;
    }

    line_follow.steer = (int16_t)(control.omega_filtered / OMEGA_MAX * (float)STEER_LIMIT);
    /* Body twist = forward translation + PID clockwise/counter-clockwise yaw.
       Keep vx independent of steering, with no sideways (vy) correction.
       The chassis mixes both wheel vectors and ramps them continuously. */
    const ChassisVelocity velocity = {control.speed, 0.0f, control.omega_filtered};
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
    ArmReceive();
    uint32_t rx_errors = line_follow.rx_errors;
    if (rx_errors != handled_rx_errors)
    {
        handled_rx_errors = rx_errors;
        input.size = 0U;
        UartRx_Discard(&rx);
        control.valid_sample = false;
        control.sample_pending = false;
        ResetSteering();
    }
    const uint32_t now = HAL_GetTick();
    const uint8_t rx_end = rx.head;
    uint8_t byte;
    while (UartRx_PopUntil(&rx, rx_end, &byte))
    {
        ParseByte(byte, now);
    }
    if (!control.armed)
    {
        return;
    }

    /* RUN is idempotent on K230. Keep retrying so a camera reboot can recover. */
    if (!input.simulated && now - control.last_run_ms >= RUN_RETRY_MS)
    {
        control.last_run_ms = now;
        if (SendRun())
            control.run_sent = true;
    }
    if (!control.valid_sample || line_follow.rx_errors != handled_rx_errors ||
        now - control.last_steer_ms >= STREAM_TIMEOUT_MS)
    {
        /* 短时丢帧：只切 STALE 状态，不停车 —— chassis target 保留上一帧
           steer，车继续走。K230 20ms 一帧，几帧抖动属正常。 */
        Hold(LINE_FOLLOW_STALE);
        /* 连续 STALL_STOP_MS 无帧：真失联/重启，停车并重新轮询 $RUN 唤醒。 */
        if (control.stream_seen && control.armed && now - control.last_steer_ms >= STALL_STOP_MS)
        {
            control.stream_seen = false;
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
    else if (control.sample_pending)
    {
        control.sample_pending = false;
        ApplySteeringSample();
    }
}

void LineFollow_SetSession(uint32_t session)
{
    input.session = session;
}
/* Older K230 firmware ignores STOP and keeps streaming. Discard while paused
   so the RX ring cannot fill during mechanism teaching or a long action group. */
void LineFollow_DiscardPausedInput(void)
{
    UartRx_Discard(&rx);
    input.size = 0;
}
void LineFollow_SetSimulated(bool simulated)
{
    input.simulated = simulated;
}
bool LineFollow_SetSpeed(float speed)
{
    if (!isfinite(speed) || speed <= 0)
        return false;
    control.speed = speed;
    return true;
}
void LineFollow_Pause(void)
{
    control.armed = false;
    control.run_sent = false;
    control.sample_pending = false;
    control.valid_sample = false;
    ResetSteering();
    Chassis_Stop();
    line_follow.target_vx_mm_s = line_follow.target_vy_mm_s = line_follow.target_omega_rad_s = 0;
    line_follow.steer = 0;
    if (line_follow.state != LINE_FOLLOW_STOPPED)
        line_follow.state = LINE_FOLLOW_IDLE;
    if (vision_uart && !input.simulated)
        (void)SendText("$STOP\n");
}
void LineFollow_Inject(int16_t error, uint8_t flags)
{
    if (!input.simulated || error < -320 || error > 320)
        return;
    if (!control.armed)
    {
        line_follow.error_px = error;
        line_follow.flags = flags;
        line_follow.last_frame_ms = HAL_GetTick();
    }
    input.frame[4] = (uint8_t)(line_follow.seq + 1U);
    input.frame[5] = (uint8_t)error;
    input.frame[6] = (uint8_t)((uint16_t)error >> 8);
    input.frame[7] = flags;
    OnSteer(HAL_GetTick());
}

#include "block_vision.h"
#include "vision_protocol.h"
#include "robot_config.h"
#include "robot_pose.h"
#include "chassis.h"
#include "zdt42_can.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Exactly one state describes the alignment lifecycle. No combinations of
 * middle_approach/middle_align/middle_done/ring_watch/enabled are possible. */
typedef enum
{
    VISION_OFF,
    WATCH_BLOCK,
    WATCH_RING,
    ALIGN_BLOCK,
    ALIGN_RING,
    HOLD_BLOCK,
    HOLD_RING,
    TASK_ALIGNMENT
} AlignmentMode;
typedef struct
{
    AlignmentMode mode;
    uint32_t session, processed, last_axis_ms, last_command_ms, errors_seen;
    uint8_t expected_phase, target, stable_frames, stable_color;
    bool actuate, simulated, phase_seen, axis_stopped;
} AlignmentContext;

volatile BlockVisionStatus block_vision;
static AlignmentContext alignment;
static UART_HandleTypeDef *vision_uart;
static uint8_t rx_byte;
static volatile uint8_t rx_ring[256], rx_head, rx_tail;
static char text_line[96];
static unsigned text_size;

static bool Color(unsigned c)
{
    return c == 'R' || c == 'G' || c == 'B';
}
static bool RingPhase(void)
{
    return alignment.expected_phase >= 4U;
}
static bool Holding(void)
{
    return alignment.mode == HOLD_BLOCK || alignment.mode == HOLD_RING;
}
static bool WatchedAlignment(void)
{
    return alignment.mode == ALIGN_BLOCK || alignment.mode == ALIGN_RING;
}
static void ArmReceive(void)
{
    if (vision_uart && vision_uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(vision_uart, &rx_byte, 1U);
}
static void StopMotion(void)
{
    Chassis_Stop();
    if (!alignment.axis_stopped)
        alignment.axis_stopped = Zdt42_Request(ZDT42_STOP, 6U, 0, 0, 0U);
}
static bool Sample(const VisionFrame *f)
{
    /* A phase-1 red BLOCK is never a phase-4 red RING. Receiving stale block
     * traffic must not acknowledge (and suppress retries of) a phase switch. */
    if (alignment.expected_phase && f->phase != alignment.expected_phase)
        return false;
    if (alignment.expected_phase && (!f->has_session || f->session != alignment.session))
        return false;
    block_vision.vision_phase = f->phase;
    block_vision.color = f->color;
    block_vision.dx = f->dx;
    block_vision.dy = f->dy;
    block_vision.deg_x100 = f->deg_x100;
    block_vision.aligned = f->aligned;
    block_vision.state = f->state;
    block_vision.last_frame_ms = HAL_GetTick();
    ++block_vision.frames;
    alignment.phase_seen = true;
    if (f->order[0])
        memcpy((void *)block_vision.order, f->order, 4);
    return true;
}
static void ParseLine(void)
{
    if (alignment.simulated)
        return;
    if (strcmp(text_line, "$POSE?") == 0)
    {
        RobotPose_Send(vision_uart);
        return;
    }
    if (strncmp(text_line, "$OK,", 4) == 0)
        return; /* standalone OK cannot move a motor */
    VisionFrame frame;
    if (!VisionProtocol_Parse(text_line, &frame) || !Sample(&frame))
        ++block_vision.bad_frames;
}
static void Configure(AlignmentMode mode, uint8_t phase, uint8_t color, bool move, bool simulated)
{
    const bool was_moving = alignment.actuate && alignment.mode != VISION_OFF;
    const uint32_t previous_session = alignment.session;
    if (was_moving)
        StopMotion();
    memset(&alignment, 0, sizeof(alignment));
    alignment.session = previous_session;
    alignment.mode = mode;
    alignment.expected_phase = phase;
    alignment.target = color;
    alignment.actuate = move;
    alignment.simulated = simulated;
    alignment.processed = block_vision.frames;
    alignment.errors_seen = block_vision.rx_errors;
    alignment.last_command_ms = HAL_GetTick() - ROBOT_VISION_RETRY_MS;
    text_size = 0;
    rx_tail = rx_head;
    block_vision.aligned = 0U;
    block_vision.phase = 1U;
    block_vision.vision_phase = phase;
    block_vision.color = '?';
    /* Never transmit STOP to freeze a sensor. The caller owns chassis stopping. */
}
void BlockVision_Init(UART_HandleTypeDef *uart)
{
    vision_uart = uart;
    rx_head = rx_tail = 0U;
    text_size = 0;
    memset(&alignment, 0, sizeof(alignment));
    memset((void *)&block_vision, 0, sizeof(block_vision));
    ArmReceive();
}
void BlockVision_RxCplt(UART_HandleTypeDef *uart)
{
    if (uart != vision_uart)
        return;
    if (HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        ++block_vision.rx_errors;
        return;
    }
    uint8_t next = (uint8_t)(rx_head + 1U);
    if (next == rx_tail)
        ++block_vision.rx_errors;
    else
    {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    ArmReceive();
}
void BlockVision_UartError(UART_HandleTypeDef *uart)
{
    if (uart == vision_uart)
        ++block_vision.rx_errors;
}
void BlockVision_SetEnabled(bool enabled)
{
    Configure(enabled ? TASK_ALIGNMENT : VISION_OFF, 0U, '?', enabled, false);
}
void BlockVision_BeginPhase(uint8_t phase, uint8_t target, bool move, bool simulated)
{
    Configure(TASK_ALIGNMENT, phase, target, move, simulated);
}
void BlockVision_SetSession(uint32_t session)
{
    alignment.session = session;
}
void BlockVision_EnableMiddleWatch(uint32_t session)
{
    Configure(WATCH_BLOCK, 1U, '?', false, false);
    alignment.session = session;
}
void BlockVision_EnableRingWatch(uint32_t session, uint8_t color)
{
    Configure(WATCH_RING, 4U, Color(color) ? color : 'R', false, false);
    alignment.session = session;
}
void BlockVision_StartAlignment(void)
{
    if (WatchedAlignment())
        alignment.actuate = true;
}
bool BlockVision_IsEnabled(void)
{
    return alignment.mode != VISION_OFF;
}
uint8_t BlockVision_MiddleStage(void)
{
    return Holding() ? 2U : WatchedAlignment() ? 1U : 0U;
}
bool BlockVision_Inject(uint8_t phase, uint8_t color, int16_t dx, int16_t dy, int16_t deg,
                        uint8_t aligned, uint8_t state)
{
    if (alignment.mode == VISION_OFF || !alignment.simulated || phase > 6U ||
        (!Color(color) && color != '?') || dx < -2000 || dx > 2000 || dy < -2000 || dy > 2000 ||
        deg < -18000 || deg > 18000 || aligned > 1U ||
        !(state == 0U || state == 1U || state == 2U || state == 8U || state == 9U))
        return false;
    const VisionFrame f = {.session = alignment.session,
                           .has_session = true,
                           .phase = phase,
                           .color = color,
                           .dx = dx,
                           .dy = dy,
                           .deg_x100 = deg,
                           .aligned = aligned,
                           .state = state};
    return Sample(&f);
}
static void ReceiveLines(void)
{
    ArmReceive();
    if (alignment.errors_seen != block_vision.rx_errors)
    {
        alignment.errors_seen = block_vision.rx_errors;
        rx_tail = rx_head;
        text_size = 0;
        alignment.stable_frames = 0U;
    }
    const uint8_t end = rx_head;
    while (rx_tail != end)
    {
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint8_t)(rx_tail + 1U);
        if (b == '\r' || b == '\n')
        {
            if (text_size)
            {
                text_line[text_size] = 0;
                ParseLine();
                text_size = 0;
            }
        }
        else if (text_size + 1U < sizeof(text_line))
            text_line[text_size++] = (char)b;
        else
        {
            text_size = 0;
            ++block_vision.bad_frames;
        }
    }
}
static void RequestPhase(uint32_t now)
{
    if (!alignment.expected_phase || alignment.simulated || alignment.phase_seen ||
        now - alignment.last_command_ms < ROBOT_VISION_RETRY_MS)
        return;
    char command[40];
    int count;
    if (alignment.mode == WATCH_BLOCK)
        count =
            snprintf(command, sizeof(command), "$MIDDLE,%lu\n", (unsigned long)alignment.session);
    else
        count =
            snprintf(command, sizeof(command), "$PHASE,%lu,%u,%c\n",
                     (unsigned long)alignment.session, alignment.expected_phase, alignment.target);
    if (vision_uart && count > 0 && (unsigned)count < sizeof(command))
        (void)HAL_UART_Transmit(vision_uart, (uint8_t *)command, (uint16_t)count, 5U);
    alignment.last_command_ms = now;
}
void BlockVision_Update(void)
{
    ReceiveLines();
    if (alignment.mode == VISION_OFF)
        return;
    const uint32_t now = HAL_GetTick();
    RequestPhase(now);
    if (Holding())
    {
        if (alignment.actuate)
            StopMotion();
        return;
    }
    if (!alignment.phase_seen || now - block_vision.last_frame_ms >= ROBOT_VISION_TIMEOUT_MS)
    {
        if (alignment.actuate)
            StopMotion();
        alignment.stable_frames = 0U;
        block_vision.phase = 1U;
        return;
    }
    bool valid =
        Color(block_vision.color) &&
        (alignment.target == '?' || block_vision.color == alignment.target) &&
        (block_vision.state == VISION_TRACKING || block_vision.state == VISION_TARGET_REACHED ||
         (!alignment.expected_phase && block_vision.state == 0U));
    if (alignment.mode == WATCH_BLOCK || alignment.mode == WATCH_RING)
    {
        bool detected =
            valid && (alignment.mode == WATCH_RING || block_vision.state == VISION_TARGET_REACHED);
        if (detected)
        {
            alignment.mode = alignment.mode == WATCH_RING ? ALIGN_RING : ALIGN_BLOCK;
            block_vision.phase = 1U;
            alignment.stable_frames = 0U;
            alignment.processed = block_vision.frames;
        }
        return; /* report readiness; the flow owner explicitly grants actuation */
    }
    if (WatchedAlignment() && !alignment.actuate)
        return;
    bool new_frame = alignment.processed != block_vision.frames;
    if (new_frame)
    {
        alignment.processed = block_vision.frames;
        if (alignment.stable_color != block_vision.color)
        {
            alignment.stable_color = block_vision.color;
            alignment.stable_frames = 0U;
            block_vision.phase = 1U;
        }
        bool centered = valid && block_vision.aligned && abs(block_vision.dx) <= ALIGN_DX_PX &&
                        abs(block_vision.dy) <= ALIGN_DY_PX &&
                        abs(block_vision.deg_x100) <=
                            (RingPhase() ? ALIGN_RING_DEG_X100 : ALIGN_BLOCK_DEG_X100);
        if (centered)
        {
            if (alignment.stable_frames < 255U)
                ++alignment.stable_frames;
        }
        else
        {
            alignment.stable_frames = 0U;
            block_vision.phase = 1U;
        }
        if (alignment.stable_frames >= (RingPhase() ? ALIGN_RING_FRAMES : ALIGN_BLOCK_FRAMES) &&
            block_vision.phase != 2U)
        {
            ++block_vision.grab_events;
            block_vision.phase = 2U;
            if (WatchedAlignment())
                alignment.mode = RingPhase() ? HOLD_RING : HOLD_BLOCK;
        }
    }
    if (!valid || block_vision.phase == 2U)
    {
        if (alignment.actuate)
            StopMotion();
        return;
    }
    if (!alignment.actuate || !new_frame)
        return;
    float vx =
        abs(block_vision.dx) > ALIGN_DX_PX ? -(float)block_vision.dx * ALIGN_FORWARD_GAIN : 0.0f;
    vx = fminf(ALIGN_FORWARD_MAX_MM_S, fmaxf(-ALIGN_FORWARD_MAX_MM_S, vx));
    const ChassisVelocity velocity = {vx, 0.0f, 0.0f};
    (void)Chassis_SetVelocity(&velocity);
    if (abs(block_vision.dy) > ALIGN_DY_PX && now - alignment.last_axis_ms >= ALIGN_GANTRY_GAP_MS)
    {
        int32_t pulses = (int32_t)block_vision.dy * ALIGN_GANTRY_GAIN;
        if (pulses > ALIGN_GANTRY_MAX_PULSES)
            pulses = ALIGN_GANTRY_MAX_PULSES;
        if (pulses < -ALIGN_GANTRY_MAX_PULSES)
            pulses = -ALIGN_GANTRY_MAX_PULSES;
        if (Zdt42_Request(ZDT42_MOVE_INCREMENT, 6U, ALIGN_GANTRY_RPM, pulses, 100U))
        {
            alignment.last_axis_ms = now;
            alignment.axis_stopped = false;
        }
    }
    else if (abs(block_vision.dy) <= ALIGN_DY_PX && !alignment.axis_stopped)
    {
        alignment.axis_stopped = Zdt42_Request(ZDT42_STOP, 6U, 0, 0, 0U);
    }
}

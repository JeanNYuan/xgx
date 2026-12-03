/* RESERVED: not in the Keil source list, main loop, command dispatcher or HTML entry.
 * Enable only after the user requests integration and physical sign checks. */
/* Camera rotates and extends with the arm. Align in image coordinates;
 * the existing metric robot_pose API remains independent and optional. */
#include "polar_align.h"
volatile PolarAlignStatus polar_align = {.configured = 1U,
                                         .theta_gain = -0.001f,
                                         .extension_gain = 2.0f,
                                         .max_angle_rad = 0.02f,
                                         .max_pulses = 100.0f};
#if defined(ZDT42_VISION_TARGET)
#include "robot_config.h"
#include "dm4310.h"
#include "zdt42_can.h"
#include "block_vision.h"
#include "control_mode.h"
#include "robot_can.h"
#include "mission.h"
#include "chassis.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static uint32_t processed, last_move_ms, move_started_ms, baseline6, baseline_dm;
static uint32_t session = 1000U, started_ms, first_frame;
static bool moving, stopped = true;
static uint32_t heartbeat_ms;
static uint8_t target_color;
static float start_q;
static double start_pulses;
static float goal_deg;
static float F32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return v;
}
static bool DmFresh(void)
{
    return dm4310.online && !dm4310.safety_fault && dm4310.state == 1U &&
           HAL_GetTick() - dm4310.updated_ms < 500U;
}
static bool AxisFresh(unsigned i)
{
    return zdt42_status[i].online && HAL_GetTick() - zdt42_status[i].updated_ms < 1200U &&
           (zdt42_status[i].motor_flags & 13U) == 1U;
}
static void Hold(void)
{
    Chassis_Stop();
    if (!stopped)
    {
        bool axis = Zdt42_Request(ZDT42_STOP, 6U, 0, 0, 0);
        bool dm = DmFresh() ? Dm4310_Hold() : Dm4310_Disable();
        stopped = axis && dm;
    }
    moving = false;
}
void PolarAlign_Stop(void)
{
    if (polar_align.state == 1U || polar_align.state == 2U)
        Hold();
    if (polar_align.state != 3U)
        polar_align.state = 0U;
}
static void Fault(uint32_t reason)
{
    Hold();
    polar_align.fault = reason;
    polar_align.state = 3U;
}
int32_t PolarAlign_Command(const uint8_t *p)
{
    unsigned op = p[1];
    if (op == 0U)
        return 1;
    if (op == 4U)
    {
        if (polar_align.state != 1U && polar_align.state != 2U)
            return -22;
        heartbeat_ms = HAL_GetTick();
        return 1;
    }
    if (op == 3U)
    {
        ControlMode_Release();
        return 1;
    }
    if (robot_can.disable_latched)
        return -3;
    if (Mission_IsActive() || control_mode.mode == CONTROL_AUTO)
        return -30;
    if (op == 1U)
    {
        if (polar_align.state == 1U || polar_align.state == 2U)
            return -30;
        float q = F32(p + 8), r = F32(p + 12), dq = F32(p + 16), dp = F32(p + 20);
        if (!isfinite(q) || !isfinite(r) || !isfinite(dq) || !isfinite(dp) ||
            fabsf(q) < 0.000001f || fabsf(q) > .01f || fabsf(r) < .01f || fabsf(r) > 100.0f ||
            dq <= 0 || dq > .05f || dp < 1 || dp > 500)
            return -1;
        polar_align.theta_gain = q;
        polar_align.extension_gain = r;
        polar_align.max_angle_rad = dq;
        polar_align.max_pulses = dp;
        polar_align.configured = 1U;
        return 1;
    }
    if (op != 2U || !(p[2] == 'R' || p[2] == 'G' || p[2] == 'B'))
        return -1;
    if (!polar_align.configured)
        return -21;
    if (!DmFresh() || !AxisFresh(4) || !AxisFresh(5) ||
        !Dm4310_PositionAllowed(dm4310.position_rad))
        return -4;
    ControlMode_Release();
    ControlMode_Claim(CONTROL_ALIGN);
    if (++session == 0U)
        session = 1000U;
    BlockVision_SetSession(session);
    /* Read camera frames/stability only; never grant its old chassis actuator. */
    BlockVision_BeginPhase(2U, p[2], false, false);
    processed = first_frame = block_vision.frames;
    last_move_ms = started_ms = heartbeat_ms = HAL_GetTick();
    moving = false;
    stopped = false;
    Hold();
    start_q = dm4310.position_rad;
    start_pulses = (double)zdt42_status[5].position_deg * PICKUP_PULSES_PER_REV / 360.0;
    target_color = p[2];
    polar_align.observation_height_deg = zdt42_status[4].position_deg;
    polar_align.state = 1U;
    polar_align.fault = 0U;
    polar_align.moves = 0U;
    return 1;
}
void PolarAlign_Update(void)
{
    if (polar_align.state != 1U && polar_align.state != 2U)
        return;
    if (control_mode.mode != CONTROL_ALIGN || robot_can.disable_latched)
    {
        PolarAlign_Stop();
        return;
    }
    Chassis_Stop();
    uint32_t now = HAL_GetTick();
    if (now - heartbeat_ms >= 2000U)
    {
        Fault(8U);
        return;
    }
    if (!DmFresh() || !AxisFresh(4) || !AxisFresh(5))
    {
        Fault(1U);
        return;
    }
    if (fabsf(zdt42_status[4].position_deg - polar_align.observation_height_deg) > .5f)
    {
        Fault(2U);
        return;
    }
    if (block_vision.frames == first_frame)
    {
        if (now - started_ms >= 1500U)
            Fault(3U);
        return;
    }
    if (now - block_vision.last_frame_ms >= 500U)
    {
        Fault(3U);
        return;
    }
    if (polar_align.state == 2U)
        return;
    if (now - started_ms >= 15000U)
    {
        Fault(9U);
        return;
    }
    bool valid = block_vision.color == target_color &&
                 (block_vision.state == 1U || block_vision.state == 2U);
    if (!valid)
    {
        Hold();
        processed = block_vision.frames;
        return;
    }
    if (moving)
    {
        if (zdt42_results[5] < 0 || now - move_started_ms >= 3000U)
        {
            Fault(5U);
            return;
        }
        if (dm4310.received == baseline_dm || zdt42_status[5].received == baseline6 ||
            fabsf(dm4310.position_rad - polar_align.goal_rad) > .005f ||
            fabsf(dm4310.velocity_rad_s) > .08f ||
            fabsf(zdt42_status[5].position_deg - goal_deg) > .5f ||
            abs(zdt42_status[5].speed_rpm) > 1)
            return;
        moving = false;
    }
    if (processed == block_vision.frames)
        return;
    processed = block_vision.frames;
    polar_align.dx = block_vision.dx;
    polar_align.dy = block_vision.dy;
    if (block_vision.phase == 2U)
    {
        Hold();
        polar_align.state = 2U;
        return;
    }
    if (now - last_move_ms < 200U)
        return;
    float dq = abs(block_vision.dx) > ALIGN_DX_PX ? polar_align.theta_gain * block_vision.dx : 0.0f;
    dq = fminf(polar_align.max_angle_rad, fmaxf(-polar_align.max_angle_rad, dq));
    float dp =
        abs(block_vision.dy) > ALIGN_DY_PX ? polar_align.extension_gain * block_vision.dy : 0.0f;
    dp = fminf(polar_align.max_pulses, fmaxf(-polar_align.max_pulses, dp));
    if (dq == 0.0f && dp == 0.0f)
        return;
    float q = dm4310.position_rad + dq;
    double pulses =
        (double)zdt42_status[5].position_deg * PICKUP_PULSES_PER_REV / 360.0 + (double)dp;
    if (!Dm4310_PositionAllowed(q) || !isfinite(pulses) || pulses < -2147483648.0 ||
        pulses > 2147483647.0)
    {
        Fault(6U);
        return;
    }
    if (fabsf(q - start_q) > .35f || fabs(pulses - start_pulses) > 1000.0)
    {
        Fault(9U);
        return;
    }
    polar_align.goal_rad = q;
    polar_align.goal_pulses = (int32_t)llround(pulses);
    goal_deg = polar_align.goal_pulses * 360.0f / PICKUP_PULSES_PER_REV;
    baseline_dm = dm4310.received;
    baseline6 = zdt42_status[5].received;
    stopped = false;
    if (!Dm4310_SetPosition(q, .3f) ||
        !Zdt42_Request(ZDT42_MOVE_ABSOLUTE, 6U, 60, polar_align.goal_pulses, 100))
    {
        Fault(7U);
        return;
    }
    moving = true;
    last_move_ms = move_started_ms = now;
    ++polar_align.moves;
}
#else
int32_t PolarAlign_Command(const uint8_t *p)
{
    (void)p;
    return -1;
}
void PolarAlign_Stop(void)
{
}
void PolarAlign_Update(void)
{
}
#endif

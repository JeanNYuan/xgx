#include "control_mode.h"
#include "robot_config.h"
#include "robot_can.h"
#include <math.h>
#include <string.h>

volatile ControlModeStatus control_mode;
volatile uint32_t middle_watch_debug;

#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "block_vision.h"
#include "mission.h"
#include "chassis.h"
#include "pickup_cycle.h"
#if defined(ROBOT_VISION_DEBUG_TARGET)
#include "polar_align.h"
#endif

/* Automatic-flow lifetime is independent of the public telemetry layout. */
typedef struct
{
    uint32_t stage_started_ms, last_run_ms, frame_baseline;
    uint32_t heartbeat_ms, session;
    bool host_controlled;
} AutomaticFlow;

static AutomaticFlow flow;

static void Owner(uint32_t mode)
{
    control_mode.mode = mode;
    control_mode.changed_ms = HAL_GetTick();
    ++control_mode.revision;
}

static void Stage(AutoStage next)
{
    control_mode.stage = (uint32_t)next;
    control_mode.wait_ms = 0U;
    flow.stage_started_ms = HAL_GetTick();
}

void ControlMode_Release(void)
{
    /* This is the single cancellation boundary for every automatic owner. */
#if defined(ROBOT_VISION_DEBUG_TARGET)
    PolarAlign_Stop();
#endif
    PickupCycle_Cancel();
    RobotCan_ReleaseManualChassis();
    robot_can.vision_enabled = 0U;
    LineFollow_Pause();
    BlockVision_SetEnabled(false);
    flow.host_controlled = false;
    control_mode.original_route = 0U;
    Stage(AUTO_IDLE);
    middle_watch_debug = 0U;
    Owner(CONTROL_MANUAL);
}

void ControlMode_Init(void)
{
    memset((void *)&control_mode, 0, sizeof(control_mode));
    flow.session = 0U;
    control_mode.approach_speed = ROBOT_APPROACH_MM_S;
    control_mode.cruise_speed = ROBOT_CRUISE_MM_S;
    ControlMode_Release();
}

void ControlMode_Claim(uint32_t owner)
{
#if defined(ROBOT_VISION_DEBUG_TARGET)
    PolarAlign_Stop();
#endif
    PickupCycle_Cancel();
    flow.host_controlled = false;
    control_mode.original_route = 0U;
    Owner(owner);
    Stage(AUTO_IDLE);
    control_mode.reason = 0U;
}

static void StartAuto(float approach, float cruise, bool from_host, bool original_route)
{
    ControlMode_Release();
    control_mode.original_route = original_route ? 1U : 0U;
    control_mode.reason = 0U;
    control_mode.approach_speed = approach;
    control_mode.cruise_speed = cruise;
    flow.host_controlled = from_host;
    flow.heartbeat_ms = HAL_GetTick();
    flow.last_run_ms = flow.heartbeat_ms - ROBOT_VISION_RETRY_MS;
    flow.frame_baseline = block_vision.frames;
    if (++flow.session == 0U)
        flow.session = 1U;
    BlockVision_EnableMiddleWatch(flow.session);
    LineFollow_SetSimulated(false);
    LineFollow_SetSession(0U);
    Owner(CONTROL_AUTO);
    Stage(AUTO_WAIT_VISION);
    control_mode.wait_ms = control_mode.original_route ? 5000U : ROBOT_BOOT_WAIT_MS;
    if (!control_mode.original_route && !PickupCycle_StartBootPose())
    {
        ControlMode_Release();
        control_mode.reason = 5U;
    }
}

void ControlMode_StartBootAuto(void)
{
    if (!robot_can.disable_latched)
        StartAuto(ROBOT_APPROACH_MM_S, ROBOT_CRUISE_MM_S, false, false);
}

int32_t ControlMode_Select(uint32_t mode, float speed, float cruise)
{
    if (mode == CONTROL_REQUEST_HEARTBEAT)
    {
        if (control_mode.mode != CONTROL_AUTO)
            return -22;
        flow.heartbeat_ms = HAL_GetTick();
        return 1;
    }
#if defined(ROBOT_VISION_DEBUG_TARGET)
    if (mode == CONTROL_AUTO)
        return -31;
#endif
    bool original_route = mode == CONTROL_REQUEST_ORIGINAL_ROUTE;
    if (original_route)
        mode = CONTROL_AUTO;
    if (mode > CONTROL_AUTO)
        return -1;
    if (mode == CONTROL_MANUAL)
    {
        if (Mission_IsActive())
            Mission_Stop(0U);
        ControlMode_Release();
        control_mode.reason = 0U;
        return 1;
    }
    if (robot_can.disable_latched)
        return -3;
    if (Mission_IsActive())
        return -30;
    if (!isfinite(speed) || speed <= 0.0f ||
        (mode == CONTROL_AUTO && (!isfinite(cruise) || cruise <= 0.0f)))
        return -1;
    if (mode == CONTROL_LINE)
    {
        if (!Chassis_IsReady())
            return -23;
        ControlMode_Release();
        control_mode.reason = 0U;
        LineFollow_SetSimulated(false);
        LineFollow_SetSession(0U);
        (void)LineFollow_SetSpeed(speed);
        LineFollow_Start();
        robot_can.vision_enabled = 1U;
        Owner(CONTROL_LINE);
    }
    else
        StartAuto(original_route ? 120.0f : speed, original_route ? 360.0f : cruise, true,
                  original_route);
    return 1;
}

static void Fail(uint32_t reason)
{
    ControlMode_Release();
    control_mode.reason = reason;
}

static void WaitTime(uint32_t now, uint32_t duration)
{
    uint32_t elapsed = now - flow.stage_started_ms;
    control_mode.wait_ms = elapsed < duration ? duration - elapsed : 0U;
}

static void StopLine(void)
{
    robot_can.vision_enabled = 0U;
    LineFollow_Pause();
}

static void BeginMechanism(bool place)
{
    Chassis_Stop();
    if (control_mode.original_route)
    {
        BlockVision_SetEnabled(false);
        Stage(place ? AUTO_FINISHED : AUTO_HOLD_BLOCK);
        return;
    }
    /* Release vision's axis-6 stop owner before sending mechanism commands.
     * The camera continues streaming; no STOP command is sent to the K230. */
    BlockVision_SetEnabled(false);
    if (place ? PickupCycle_StartPlace() : PickupCycle_StartStore())
        Stage(place ? AUTO_PLACE_BLOCK : AUTO_HOLD_BLOCK);
    else
        Fail(5U);
}

static void BeginRingSearch(void)
{
    BlockVision_EnableRingWatch(flow.session, 'R');
    (void)LineFollow_SetSpeed(control_mode.cruise_speed);
    LineFollow_Start();
    robot_can.vision_enabled = 1U;
    Stage(AUTO_FOLLOW_RING);
}

static void UpdateVisionWait(uint32_t now, uint8_t alignment)
{
    Chassis_Stop();
    if (!control_mode.original_route)
        PickupCycle_Update();
    if (!control_mode.original_route && pickup_cycle.state == PICKUP_FAULT)
    {
        Fail(50U + pickup_cycle.fault);
        return;
    }
    WaitTime(now, control_mode.original_route ? 5000U : ROBOT_BOOT_WAIT_MS);
    if (!control_mode.original_route && pickup_cycle.wait_ms > control_mode.wait_ms)
        control_mode.wait_ms = pickup_cycle.wait_ms;
    if (control_mode.wait_ms == 0U &&
        (control_mode.original_route || pickup_cycle.state == PICKUP_DONE))
    {
        if (now - flow.last_run_ms >= ROBOT_VISION_RETRY_MS)
        {
            flow.last_run_ms = now;
            LineFollow_SendRun();
        }
        if (block_vision.frames - flow.frame_baseline >= ROBOT_VISION_READY_FRAMES &&
            block_vision.vision_phase == 1U &&
            now - block_vision.last_frame_ms < ROBOT_VISION_READY_MS && Chassis_IsReady())
        {
            /* This leg is a fixed body velocity, NOT line following. */
            if (alignment == 0U)
            {
                const ChassisVelocity v = {control_mode.approach_speed, 0.0f, 0.0f};
                if (Chassis_SetVelocity(&v))
                    Stage(AUTO_APPROACH_BLOCK);
            }
            else
            {
                BlockVision_StartAlignment();
                if (alignment == 1U)
                    Stage(AUTO_ALIGN_BLOCK);
                else
                    BeginMechanism(false);
            }
        }
    }
}

static void UpdateMechanism(uint32_t now)
{
    Chassis_Stop();
    if (control_mode.original_route)
    {
        WaitTime(now, 5000U);
        if (control_mode.wait_ms == 0U)
        {
            BeginRingSearch();
        }
        return;
    }
    PickupCycle_Update();
    control_mode.wait_ms = pickup_cycle.wait_ms;
    if (pickup_cycle.state == PICKUP_FAULT)
    {
        Fail(50U + pickup_cycle.fault);
    }
    else if (pickup_cycle.state == PICKUP_DONE && control_mode.stage == AUTO_PLACE_BLOCK)
    {
        Stage(AUTO_FINISHED);
    }
    else if (pickup_cycle.state == PICKUP_DONE)
    {
        BeginRingSearch();
    }
}

void ControlMode_Update(void)
{
    const uint32_t now = HAL_GetTick();
    if (robot_can.disable_latched)
    {
        if (control_mode.mode != CONTROL_MANUAL)
            ControlMode_Release();
        return;
    }
    if (control_mode.mode == CONTROL_GROUP && !Mission_IsActive())
    {
        ControlMode_Claim(CONTROL_MANUAL);
        return;
    }
    if (control_mode.mode != CONTROL_AUTO)
        return;
    if (Mission_IsActive())
    {
        Fail(2U);
        return;
    }
    if (flow.host_controlled && now - flow.heartbeat_ms >= ROBOT_HOST_TIMEOUT_MS)
    {
        Fail(1U);
        return;
    }
    if ((control_mode.stage == AUTO_APPROACH_BLOCK || control_mode.stage == AUTO_ALIGN_BLOCK ||
         control_mode.stage == AUTO_FOLLOW_RING || control_mode.stage == AUTO_ALIGN_RING) &&
        now - block_vision.last_frame_ms >= ROBOT_VISION_TIMEOUT_MS)
    {
        Fail(3U);
        return;
    }
    if (control_mode.stage == AUTO_FOLLOW_RING && now - flow.stage_started_ms >= ROBOT_LINE_TIMEOUT_MS &&
        now - line_follow.last_frame_ms >= ROBOT_LINE_TIMEOUT_MS)
    {
        Fail(4U);
        return;
    }

    const uint8_t alignment = BlockVision_MiddleStage();
    switch ((AutoStage)control_mode.stage)
    {
    case AUTO_WAIT_VISION:
        UpdateVisionWait(now, alignment);
        break;
    case AUTO_APPROACH_BLOCK:
        if (alignment)
        {
            Chassis_Stop();
            BlockVision_StartAlignment();
            if (alignment == 1U)
                Stage(AUTO_ALIGN_BLOCK);
            else
                BeginMechanism(false);
        }
        break;
    case AUTO_ALIGN_BLOCK:
        if (alignment == 2U)
        {
            Chassis_Stop();
            BeginMechanism(false);
        }
        break;
    case AUTO_HOLD_BLOCK:
    case AUTO_PLACE_BLOCK:
        UpdateMechanism(now);
        break;
    case AUTO_FOLLOW_RING:
        if (alignment)
        {
            StopLine();
            BlockVision_StartAlignment();
            if (alignment == 1U)
                Stage(AUTO_ALIGN_RING);
            else
                BeginMechanism(true);
        }
        break;
    case AUTO_ALIGN_RING:
        if (alignment == 2U)
        {
            Chassis_Stop();
            BeginMechanism(true);
        }
        break;
    case AUTO_FINISHED:
        Chassis_Stop();
        break;
    default:
        break;
    }
    /* Keep the old host debug field as a derived value, not another state machine. */
    middle_watch_debug =
        (control_mode.stage >= AUTO_APPROACH_BLOCK ? 3U : 0U) | (((uint32_t)alignment & 3U) << 3);
}
#else
void ControlMode_Init(void)
{
    control_mode.mode = CONTROL_MANUAL;
    control_mode.revision = 1U;
}
void ControlMode_StartBootAuto(void)
{
}
void ControlMode_Release(void)
{
    control_mode.mode = CONTROL_MANUAL;
    ++control_mode.revision;
}
void ControlMode_Claim(uint32_t owner)
{
    (void)owner;
}
int32_t ControlMode_Select(uint32_t mode, float speed, float cruise)
{
    (void)speed;
    (void)cruise;
    if (mode)
        return -1;
    ControlMode_Release();
    return 1;
}
void ControlMode_Update(void)
{
}
#endif

/* One-block bench sequence. The workflow owns chassis/vision; this module
 * owns only the mechanism steps. Host-uploaded mission groups are untouched. */
#include "pickup_cycle.h"

volatile PickupCycleStatus pickup_cycle;

#if defined(ZDT42_VISION_TARGET)
#include "robot_config.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include "dm4310.h"
#include "hiwonder_servo.h"
#include "sg90_gripper.h"
#include <math.h>
#include <stdlib.h>

typedef enum
{
    HEIGHT,
    EXTENSION,
    GIMBAL,
    TURNTABLE,
    GRIP,
    RING_GIMBAL,
    RING_EXTENSION
} StepType;
typedef struct
{
    StepType type;
    float target;
    uint32_t speed, duration;
} Step;

static const Step boot_steps[] = {
    {GRIP, GRIPPER_OPEN_US, 0, 20},
    {GIMBAL, PICKUP_BOOT_GIMBAL_RAD, 5, 0},
};
/* Confirmed pickup steps only. The tray descent height is not calibrated:
 * finish by holding the block, never release or resume line following here. */
static const Step store_steps[] = {
    {HEIGHT, PICKUP_DOWN_PULSES, 1500, 0},
    {TURNTABLE, 100, 0, 500},
    {GRIP, GRIPPER_CLOSE_US, 0, 20},
    {HEIGHT, PICKUP_CARRY_PULSES, 1500, 0},
    {GIMBAL, PICKUP_TRAY_GIMBAL_RAD, PICKUP_TRAY_GIMBAL_SPEED_RAD_S, 0},
    {EXTENSION, PICKUP_TRAY_EXTENSION_PULSES, 350, 0},
};
/* Return the same tray slot to 100 degrees. Retrieve at the height at which
 * it was stored, then restore the measured ring pose before lowering. Never
 * reuse the old fixed extension target after visual ring alignment. */
static const Step place_steps[] = {
    {HEIGHT, 0, 1500, 0},
    {TURNTABLE, 100, 0, 500},
    {GIMBAL, PICKUP_TRAY_GIMBAL_RAD, PICKUP_TRAY_GIMBAL_SPEED_RAD_S, 0},
    {EXTENSION, PICKUP_TRAY_EXTENSION_PULSES, 350, 0},
    {HEIGHT, PICKUP_CARRY_PULSES, 1500, 0},
    {GRIP, GRIPPER_CLOSE_US, 0, 20},
    {HEIGHT, 0, 1500, 0},
    {RING_GIMBAL, 0, 5, 0},
    {RING_EXTENSION, 0, 350, 0},
    {HEIGHT, PICKUP_DOWN_PULSES, 1500, 0},
    {GRIP, GRIPPER_OPEN_US, 0, 20},
    {HEIGHT, PICKUP_CARRY_PULSES, 1500, 0},
};

typedef struct
{
    uint32_t entered_ms, issued_ms, baseline, stable_since, reached_ms, enable_ms;
    bool prepared, stable, waiting;
} StepExecution;

static StepExecution execution;

static bool Active(void)
{
    return pickup_cycle.state == PICKUP_STORE || pickup_cycle.state == PICKUP_PLACE ||
           pickup_cycle.state == PICKUP_BOOT;
}
static const Step *Current(void)
{
    const Step *steps = pickup_cycle.state == PICKUP_BOOT    ? boot_steps
                        : pickup_cycle.state == PICKUP_STORE ? store_steps
                                                             : place_steps;
    return &steps[pickup_cycle.step];
}
static bool AxisFresh(unsigned id)
{
    const volatile Zdt42Status *s = &zdt42_status[id - 1U];
    return s->online && HAL_GetTick() - s->updated_ms < 1200U;
}
static bool DmFresh(void)
{
    return !dm4310.safety_fault && dm4310.online && HAL_GetTick() - dm4310.updated_ms < 500U &&
           isfinite(dm4310.position_rad);
}
static bool ServoFresh(void)
{
    const volatile HiwonderServoStatus *s = &hiwonder_servo[0];
    uint32_t now = HAL_GetTick();
    return s->online && (s->valid & 25U) == 25U &&
           now - s->updated_ms[HIWONDER_POS] < HIWONDER_SERVO_STALE_MS &&
           now - s->updated_ms[HIWONDER_LOAD] < HIWONDER_SERVO_STALE_MS &&
           now - s->updated_ms[HIWONDER_MODE] < HIWONDER_SERVO_STALE_MS;
}
static bool Ready(void)
{
    if (pickup_cycle.state == PICKUP_BOOT)
        return DmFresh() && dm4310.state == 1U && Gripper_IsReady();
    return AxisFresh(5) && AxisFresh(6) && DmFresh() && ServoFresh() && Gripper_IsReady() &&
           (zdt42_status[4].motor_flags & 13U) == 1U && (zdt42_status[5].motor_flags & 13U) == 1U &&
           dm4310.state == 1U && hiwonder_servo[0].loaded == 1U && hiwonder_servo[0].mode == 0U;
}
static void Stop(void)
{
    (void)Zdt42_Request(ZDT42_STOP, 5, 0, 0, 0);
    (void)Zdt42_Request(ZDT42_STOP, 6, 0, 0, 0);
    (void)HiwonderServo_Request(HIWONDER_STOP, 7, 0, 0);
    Gripper_Hold();
    if (DmFresh() && dm4310.state == 1U)
        (void)Dm4310_Hold();
    else
        (void)Dm4310_Disable();
}
static void Fault(uint32_t reason)
{
    Stop();
    pickup_cycle.fault = reason;
    pickup_cycle.state = PICKUP_FAULT;
    pickup_cycle.wait_ms = 0;
}
void PickupCycle_Cancel(void)
{
    if (Active() || pickup_cycle.state == PICKUP_WAIT_TRAY_HEIGHT)
        Stop();
    /* Leave fault/step/inventory visible for diagnosis until the next start. */
    if (pickup_cycle.state != PICKUP_FAULT)
        pickup_cycle.state = PICKUP_IDLE;
    pickup_cycle.wait_ms = 0;
}
static bool Start(uint32_t state)
{
    if (Active() || robot_can.disable_latched)
        return false;
    pickup_cycle.state = state;
    pickup_cycle.count = state == PICKUP_BOOT    ? sizeof(boot_steps) / sizeof(Step)
                         : state == PICKUP_STORE ? sizeof(store_steps) / sizeof(Step)
                                                 : sizeof(place_steps) / sizeof(Step);
    pickup_cycle.step = pickup_cycle.issued = pickup_cycle.fault = pickup_cycle.wait_ms = 0;
    execution.prepared = execution.stable = execution.waiting = false;
    execution.entered_ms = HAL_GetTick();
    execution.enable_ms = execution.entered_ms - 500U;
    return true;
}
bool PickupCycle_StartBootPose(void)
{
    return Start(PICKUP_BOOT);
}
bool PickupCycle_StartStore(void)
{
    if (!Start(PICKUP_STORE))
        return false;
    pickup_cycle.inventory = 0;
    return true;
}
bool PickupCycle_StartPlace(void)
{
    if (pickup_cycle.inventory != 1U || !DmFresh() || !AxisFresh(6) ||
        !Dm4310_PositionAllowed(dm4310.position_rad))
        return false;
    float pulses = zdt42_status[5].position_deg * (PICKUP_PULSES_PER_REV / 360.0f);
    if (!isfinite(pulses) || fabsf(pulses) > 2000000.0f)
        return false;
    pickup_cycle.ring_gimbal_rad = dm4310.position_rad;
    pickup_cycle.ring_extension_pulses = (int32_t)lroundf(pulses);
    return Start(PICKUP_PLACE);
}
static unsigned Axis(const Step *s)
{
    return s->type == HEIGHT ? 5U : 6U;
}
static float Target(const Step *s)
{
    return s->type == RING_GIMBAL      ? pickup_cycle.ring_gimbal_rad
           : s->type == RING_EXTENSION ? (float)pickup_cycle.ring_extension_pulses
                                       : s->target;
}
static bool Issue(const Step *s)
{
    execution.issued_ms = HAL_GetTick();
    switch (s->type)
    {
    case HEIGHT:
    case EXTENSION:
    case RING_EXTENSION:
        execution.baseline = zdt42_status[Axis(s) - 1U].received;
        return Zdt42_Request(ZDT42_MOVE_ABSOLUTE, Axis(s), s->speed, (int32_t)lroundf(Target(s)),
                             250);
    case GIMBAL:
    case RING_GIMBAL:
        execution.baseline = dm4310.received;
        return Dm4310_SetPosition(Target(s), (float)s->speed);
    case TURNTABLE:
        execution.baseline = hiwonder_servo[0].received;
        return HiwonderServo_Request(HIWONDER_MOVE, 7, (uint32_t)lroundf(s->target / 0.24f),
                                     s->duration) == 1;
    case GRIP:
        execution.baseline = gripper.completed;
        return Gripper_Command(1, (uint32_t)s->target, s->duration) == 1;
    }
    return false;
}
static bool Reached(const Step *s)
{
    bool arrived = false;
    uint32_t now = HAL_GetTick();
    switch (s->type)
    {
    case HEIGHT:
    case EXTENSION:
    case RING_EXTENSION:
    {
        const volatile Zdt42Status *axis = &zdt42_status[Axis(s) - 1U];
        if (zdt42_results[Axis(s) - 1U] < 0)
        {
            Fault(3);
            return false;
        }
        float degrees = Target(s) * (360.0f / PICKUP_PULSES_PER_REV);
        arrived = axis->received != execution.baseline && zdt42_results[Axis(s) - 1U] == ZDT42_RESULT_ACK &&
                  fabsf(axis->position_deg - degrees) <= 0.5f && abs(axis->speed_rpm) <= 1;
        break;
    }
    case GIMBAL:
    case RING_GIMBAL:
        arrived = dm4310.received != execution.baseline && fabsf(dm4310.position_rad - Target(s)) <= 0.02f &&
                  fabsf(dm4310.velocity_rad_s) < 0.08f;
        break;
    case TURNTABLE:
        if (hiwonder_servo[0].result < 0)
        {
            Fault(3);
            return false;
        }
        arrived = hiwonder_servo[0].received != execution.baseline &&
                  now - hiwonder_servo[0].updated_ms[HIWONDER_POS] <= now - execution.issued_ms &&
                  fabsf(hiwonder_servo[0].position * 0.24f - s->target) <= 0.75f;
        break;
    case GRIP:
        /* SG90 has no feedback. Only the commanded PWM transition is confirmed. */
        arrived = gripper.enabled && !gripper.moving && gripper.completed != execution.baseline &&
                  gripper.pulse_us == (uint32_t)s->target;
        break;
    }
    if (!arrived)
    {
        execution.stable = false;
        return false;
    }
    if (!execution.stable)
    {
        execution.stable = true;
        execution.stable_since = now;
    }
    return now - execution.stable_since >= 250U;
}
void PickupCycle_Update(void)
{
    if (!Active())
        return;
    if (robot_can.disable_latched)
    {
        Fault(4);
        return;
    }
    uint32_t now = HAL_GetTick();
    if (!execution.prepared)
    {
        if (now - execution.entered_ms >= PICKUP_STEP_TIMEOUT_MS)
        {
            Fault(1);
            return;
        }
        if (!Ready())
        {
            if (now - execution.enable_ms >= 500U)
            {
                execution.enable_ms = now;
                for (unsigned id = 5; pickup_cycle.state != PICKUP_BOOT && id <= 6; ++id)
                    if (AxisFresh(id) && !(zdt42_status[id - 1U].motor_flags & 1U))
                        (void)Zdt42_Request(ZDT42_ENABLE, id, 0, 0, 0);
                if (DmFresh() && dm4310.state == 0U)
                    (void)Dm4310_Enable();
                if (pickup_cycle.state != PICKUP_BOOT && ServoFresh())
                {
                    if (hiwonder_servo[0].mode != 0U)
                        (void)HiwonderServo_Request(HIWONDER_POSITION_MODE, 7, 0, 0);
                    else if (!hiwonder_servo[0].loaded)
                        (void)HiwonderServo_Request(HIWONDER_ENABLE, 7, 0, 0);
                }
            }
            return;
        }
        execution.prepared = true;
        execution.entered_ms = now;
    }
    if (!Ready())
    {
        Fault(2);
        return;
    }
    if (execution.waiting)
    {
        uint32_t elapsed = now - execution.reached_ms;
        pickup_cycle.wait_ms = elapsed < PICKUP_STEP_GAP_MS ? PICKUP_STEP_GAP_MS - elapsed : 0U;
        if (pickup_cycle.wait_ms)
            return;
        execution.waiting = false;
        pickup_cycle.issued = 0;
        execution.stable = false;
        if (++pickup_cycle.step == pickup_cycle.count)
        {
            if (pickup_cycle.state == PICKUP_STORE)
            {
                pickup_cycle.state = PICKUP_WAIT_TRAY_HEIGHT;
                pickup_cycle.inventory = 2U; /* Held by the gripper, NOT stored. */
                --pickup_cycle.step;         /* Display the final completed step, not count+1. */
            }
            else
            {
                pickup_cycle.inventory = 0U;
                pickup_cycle.state = PICKUP_DONE;
            }
            return;
        }
        execution.entered_ms = now;
    }
    if (now - execution.entered_ms >= PICKUP_STEP_TIMEOUT_MS)
    {
        Fault(5);
        return;
    }
    const Step *s = Current();
    if (!pickup_cycle.issued)
    {
        if (Issue(s))
            pickup_cycle.issued = 1;
        return;
    }
    if (Reached(s))
    {
        execution.reached_ms = now;
        execution.waiting = true;
        pickup_cycle.wait_ms = PICKUP_STEP_GAP_MS;
    }
}
#else
bool PickupCycle_StartBootPose(void)
{
    return false;
}
bool PickupCycle_StartStore(void)
{
    return false;
}
bool PickupCycle_StartPlace(void)
{
    return false;
}
void PickupCycle_Update(void)
{
}
void PickupCycle_Cancel(void)
{
}
#endif

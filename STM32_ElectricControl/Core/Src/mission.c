#include "mission.h"
#include "robot_can.h"
#include "line_follow.h"
#include "block_vision.h"
#include "chassis.h"
#include "zdt42_can.h"
#include "dm4310.h"
#include "robot_pose.h"
#include "hiwonder_servo.h"
#include "sg90_gripper.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct
{
    uint8_t raw[MISSION_STEPS][32], count;
    uint16_t received;
    bool ready;
} Group;
static Group groups[MISSION_GROUPS];
volatile MissionStatus mission;
static uint32_t entered, heartbeat, step_started, stable_since, stop_mask;
static bool stable, ring_seen, confirmed;
typedef struct
{
    uint32_t issued_ms, stable_since, baseline;
    float target;
    bool issued, stable, done;
} StepExecution;
static StepExecution execution[MISSION_STEPS];
static uint32_t batch_end;
static bool batch_active;
static uint8_t picked_color;
static uint16_t last_ring;
static uint32_t queried_group;
static uint32_t U32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static float F32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return v;
}
static bool Color(uint32_t c)
{
    return c == 'R' || c == 'G' || c == 'B';
}
static bool Running(void)
{
    return mission.state == MISSION_ROUTE_PICK || mission.state == MISSION_ROUTE_DROP ||
           mission.state == MISSION_PREPARE || mission.state == MISSION_ALIGN ||
           mission.state == MISSION_ACT || mission.state == MISSION_TEST_GROUP;
}
bool Mission_IsActive(void)
{
    return Running() || stop_mask != 0;
}
static void State(uint32_t state)
{
    mission.state = state;
    entered = HAL_GetTick();
    ++mission.events;
    stable = false;
}
static bool AxisReady(unsigned id)
{
    const volatile Zdt42Status *s = &zdt42_status[id - 1];
    return s->online && HAL_GetTick() - s->updated_ms < 1200U && (s->motor_flags & 13U) == 1U;
}
static bool ServoReady(unsigned id)
{
    if (id != 7U)
        return false;
    const volatile HiwonderServoStatus *s = &hiwonder_servo[id - 7];
    uint32_t now = HAL_GetTick();
    return (s->valid & 27U) == 27U && now - s->updated_ms[0] < 1500U &&
           now - s->updated_ms[1] < 1500U && now - s->updated_ms[3] < 1500U &&
           now - s->updated_ms[4] < 1500U && s->loaded == 1U && s->mode == 0U;
}
static bool DmReady(void)
{
    return !dm4310.safety_fault && dm4310.online && HAL_GetTick() - dm4310.updated_ms < 500U &&
           dm4310.state == 1U;
}
static bool StepReady(const uint8_t *p)
{
    return (p[3] == 1 || p[3] == 7)   ? AxisReady(p[4])
           : (p[3] == 2 || p[3] == 6) ? DmReady()
           : p[3] == 3                ? ServoReady(p[4])
           : p[3] == 5                ? Gripper_IsReady()
                                      : true;
}
static void PauseVision(void)
{
    robot_can.vision_enabled = 0;
    LineFollow_Pause();
    if (BlockVision_IsEnabled())
        BlockVision_SetEnabled(false);
    Chassis_Stop();
}
void Mission_Stop(uint32_t reason)
{
    bool motion = mission.mode != MISSION_DRY_RUN && Running();
    PauseVision();
    mission.fault = reason;
    mission.waiting_confirmation = 0;
    batch_active = false;
    confirmed = false;
    if (motion)
    {
        Gripper_Hold();
        stop_mask = 7U;
        (void)Zdt42_StopAllFast();
        if (DmReady())
            (void)Dm4310_Hold();
        else
            (void)Dm4310_Disable();
    }
    State(reason ? MISSION_FAULT : MISSION_STOPPED);
}
void Mission_Init(void)
{
    memset(groups, 0, sizeof(groups));
    memset((void *)&mission, 0, sizeof(mission));
    mission.line_speed = 80;
    stop_mask = 0;
    ring_seen = false;
    queried_group = 0;
}
uint32_t Mission_QueriedGroup(void)
{
    return queried_group;
}
uint32_t Mission_GroupHash(uint32_t group)
{
    if (group >= MISSION_GROUPS || !groups[group].ready)
        return 0;
    const Group *g = &groups[group];
    uint32_t hash = (2166136261U ^ g->count) * 16777619U;
    for (unsigned i = 0; i < g->count; i++)
        for (unsigned b = 0; b < 32; b++)
            hash = (hash ^ g->raw[i][b]) * 16777619U;
    return hash;
}
static uint32_t Hash(void)
{
    uint32_t hash = 2166136261U;
    for (unsigned g = 0; g < MISSION_GROUPS; g++)
    {
        if (!groups[g].ready)
            return 0;
        hash = (hash ^ groups[g].count) * 16777619U;
        for (unsigned i = 0; i < groups[g].count; i++)
            for (unsigned b = 0; b < 32; b++)
                hash = (hash ^ groups[g].raw[i][b]) * 16777619U;
    }
    return hash;
}
void Mission_InvalidateGimbalGroups(void)
{
    for (unsigned g = 0; g < MISSION_GROUPS; g++)
        for (unsigned i = 0; i < groups[g].count; i++)
            if ((groups[g].raw[i][3] == 2U || groups[g].raw[i][3] == 6U))
            {
                groups[g].ready = false;
                break;
            }
    mission.profile_mask = 0;
    for (unsigned g = 0; g < MISSION_GROUPS; g++)
        if (groups[g].ready)
            mission.profile_mask |= 1U << g;
    mission.profile_hash = Hash();
}
static bool ValidStep(const uint8_t *p)
{
    uint8_t type = p[3], id = p[4];
    uint32_t ms = U32(p + 16), timeout = U32(p + 20);
    if (timeout < 500U || timeout > 120000U || ms > 60000U || p[28] > 1U)
        return false;
    if (type == 1)
    {
        uint16_t rpm = (uint16_t)((uint16_t)p[6] | ((uint16_t)p[7] << 8));
        return (id == 5 || id == 6) && rpm > 0 && rpm <= 3000 && isfinite(F32(p + 12)) &&
               p[28] == 0;
    }
    if (type == 2)
        return isfinite(F32(p + 8)) && Dm4310_PositionAllowed(F32(p + 8)) &&
               isfinite(F32(p + 12)) && F32(p + 12) > 0 && p[28] == 0;
    if (type == 6)
    {
        float q;
        return id == 0 && Dm4310_WorldToPosition(F32(p + 8), &q) && isfinite(F32(p + 12)) &&
               F32(p + 12) > 0 && p[28] == 0;
    }
    if (type == 7)
    {
        int32_t pulses;
        float degrees;
        uint16_t rpm = (uint16_t)((uint16_t)p[6] | ((uint16_t)p[7] << 8));
        return rpm > 0 && rpm <= 3000 && RobotPose_AxisTarget(id, F32(p + 8), &pulses, &degrees) &&
               p[28] == 0;
    }
    if (type == 3)
        return id == 7 && isfinite(F32(p + 8)) && F32(p + 8) >= 0 && F32(p + 8) <= 240 &&
               ms <= 30000U && timeout > ms && p[28] == 0;
    if (type == 5)
        return id == 0 && U32(p + 8) >= 500U && U32(p + 8) <= 2500U && ms <= 30000U &&
               timeout > ms && p[28] == 0;
    return ((type == 4 && timeout > ms) || type == 8) && p[28] == 0;
}
static void BeginGroup(uint32_t group, uint32_t state)
{
    mission.group = group;
    mission.group_count = groups[group].ready ? groups[group].count : 0;
    mission.step = 0;
    batch_active = false;
    confirmed = false;
    step_started = HAL_GetTick();
    mission.waiting_confirmation = 0;
    State(state);
}
static void Route(bool placing)
{
    PauseVision();
    LineFollow_SetSimulated(mission.mode != MISSION_K230);
    if (mission.mode != MISSION_DRY_RUN)
    {
        (void)LineFollow_SetSpeed(mission.line_speed);
        LineFollow_Start();
        robot_can.vision_enabled = 1;
    }
    mission.phase = 0;
    mission.target = '?';
    State(placing ? MISSION_ROUTE_DROP : MISSION_ROUTE_PICK);
}
static void Phase(uint32_t phase)
{
    PauseVision();
    mission.phase = phase;
    mission.target = phase <= 3 ? '?' : mission.inventory[phase == 4 ? 2 : phase - 5];
    if (phase >= 4 && !Color(mission.target))
    {
        Mission_Stop(6);
        return;
    }
    BeginGroup((phase - 1U) * 2U, MISSION_PREPARE);
}
static void BeginAlign(void)
{
    BlockVision_BeginPhase((uint8_t)mission.phase, (uint8_t)mission.target,
                           mission.mode != MISSION_DRY_RUN, mission.mode != MISSION_K230);
    State(MISSION_ALIGN);
}
static void GroupDone(void)
{
    if (mission.state == MISSION_TEST_GROUP)
    {
        mission.waiting_confirmation = 0;
        State(MISSION_DONE);
        return;
    }
    if (mission.state == MISSION_PREPARE)
    {
        BeginAlign();
        return;
    }
    if (mission.phase <= 3)
    {
        unsigned slot = mission.phase == 3 ? 2 : (unsigned)mission.phase - 1;
        mission.inventory[slot] = picked_color;
        if (mission.phase == 3)
            Route(true);
        else
            Phase(mission.phase + 1U);
    }
    else
    {
        mission.inventory[mission.phase == 4 ? 2 : mission.phase - 5] = 0;
        if (mission.phase == 6)
        {
            PauseVision();
            State(MISSION_DONE);
        }
        else
            Phase(mission.phase + 1U);
    }
}
static bool Issue(const uint8_t *p, StepExecution *e)
{
    uint32_t type = p[3], id = p[4];
    e->issued_ms = HAL_GetTick();
    e->stable = false;
    if (type == 1)
    {
        e->baseline = zdt42_status[id - 1].received;
        return Zdt42_Request(ZDT42_MOVE_ABSOLUTE, (uint8_t)id,
                             (int32_t)((uint16_t)p[6] | ((uint16_t)p[7] << 8)), (int32_t)U32(p + 8),
                             p[5]);
    }
    if (type == 2)
    {
        e->baseline = dm4310.received;
        return Dm4310_SetPosition(F32(p + 8), F32(p + 12));
    }
    if (type == 6)
    {
        if (!Dm4310_WorldToPosition(F32(p + 8), &e->target))
        {
            Mission_Stop(4);
            return false;
        }
        e->baseline = dm4310.received;
        return Dm4310_SetPosition(e->target, F32(p + 12));
    }
    if (type == 7)
    {
        int32_t pulses;
        if (!RobotPose_AxisTarget(id, F32(p + 8), &pulses, &e->target))
        {
            Mission_Stop(4);
            return false;
        }
        e->baseline = zdt42_status[id - 1].received;
        return Zdt42_Request(ZDT42_MOVE_ABSOLUTE, (uint8_t)id,
                             (int32_t)((uint16_t)p[6] | ((uint16_t)p[7] << 8)), pulses, p[5]);
    }
    if (type == 3)
    {
        e->baseline = hiwonder_servo[id - 7].received;
        return HiwonderServo_Request(HIWONDER_MOVE, id, (uint32_t)lroundf(F32(p + 8) / 0.24f),
                                     U32(p + 16)) == 1;
    }
    if (type == 5)
    {
        e->baseline = gripper.completed;
        return Gripper_Command(1U, U32(p + 8), U32(p + 16)) == 1;
    }
    if (type == 8)
    {
        mission.waiting_confirmation = 1;
        confirmed = false;
    }
    return true;
}
static bool Reached(const uint8_t *p, StepExecution *e)
{
    uint32_t type = p[3], id = p[4], now = HAL_GetTick();
    if (type == 4)
        return now - e->issued_ms >= U32(p + 16);
    if (type == 5)
        return gripper.enabled && !gripper.moving && gripper.completed != e->baseline &&
               gripper.pulse_us == U32(p + 8);
    if (type == 8)
        return confirmed;
    bool arrived = false;
    if (type == 1)
    {
        const volatile Zdt42Status *s = &zdt42_status[id - 1];
        if (zdt42_results[id - 1] < 0)
        {
            Mission_Stop(4);
            return false;
        }
        arrived = s->received > e->baseline && zdt42_results[id - 1] == ZDT42_RESULT_ACK &&
                  fabsf(s->position_deg - F32(p + 12)) <= 0.5f && abs(s->speed_rpm) <= 1;
    }
    if (type == 7)
    {
        const volatile Zdt42Status *s = &zdt42_status[id - 1];
        if (zdt42_results[id - 1] < 0)
        {
            Mission_Stop(4);
            return false;
        }
        arrived = s->received > e->baseline && zdt42_results[id - 1] == ZDT42_RESULT_ACK &&
                  fabsf(s->position_deg - e->target) <= 0.5f && abs(s->speed_rpm) <= 1;
    }
    if (type == 6)
        arrived = dm4310.received > e->baseline &&
                  fabsf(dm4310.position_rad - e->target) <= 0.02f &&
                  fabsf(dm4310.velocity_rad_s) < 0.08f;
    if (type == 2)
        arrived = dm4310.received > e->baseline &&
                  fabsf(dm4310.position_rad - F32(p + 8)) <= 0.02f &&
                  fabsf(dm4310.velocity_rad_s) < 0.08f;
    if (type == 3)
    {
        const volatile HiwonderServoStatus *s = &hiwonder_servo[id - 7];
        if (s->result < 0)
        {
            Mission_Stop(4);
            return false;
        }
        bool new_position =
            s->received > e->baseline && now - s->updated_ms[0] <= now - e->issued_ms;
        arrived =
            new_position && (p[28] == 1 ? now - e->issued_ms >= U32(p + 16)
                                        : fabsf((float)s->position * 0.24f - F32(p + 8)) <= 0.75f);
    }
    if (!arrived)
    {
        e->stable = false;
        return false;
    }
    if (!e->stable)
    {
        e->stable = true;
        e->stable_since = now;
    }
    return now - e->stable_since >= 250U;
}
/* Byte 29 joins this step to the previous batch. Each member owns its arrival state.
 * Commands are submitted in one poll, then the whole batch waits at a barrier.
 * Physical buses serialize packets; this is concurrent motion, not hardware sync. */
static void StepGroup(void)
{
    if (mission.step >= mission.group_count)
    {
        GroupDone();
        return;
    }
    uint32_t now = HAL_GetTick();
    if (!batch_active)
    {
        batch_end = mission.step + 1U;
        while (batch_end < mission.group_count && groups[mission.group].raw[batch_end][29])
            ++batch_end;
        memset(execution, 0, sizeof(execution));
        confirmed = false;
        mission.waiting_confirmation = 0;
        step_started = now;
        batch_active = true;
    }
    /* Check all unfinished members before issuing any new command. */
    for (uint32_t i = mission.step; i < batch_end; ++i)
    {
        const uint8_t *p = groups[mission.group].raw[i];
        if (execution[i].done)
            continue;
        if (now - step_started >= U32(p + 20))
        {
            Mission_Stop(5);
            return;
        }
        if (mission.mode != MISSION_DRY_RUN && !StepReady(p))
        {
            Mission_Stop(3);
            return;
        }
    }
    bool all_done = true;
    for (uint32_t i = mission.step; i < batch_end; ++i)
    {
        const uint8_t *p = groups[mission.group].raw[i];
        StepExecution *e = &execution[i];
        if (e->done)
            continue;
        if (!e->issued)
        {
            if (mission.mode == MISSION_DRY_RUN)
            {
                e->issued = true;
                e->issued_ms = now;
                if (p[3] == 8)
                    mission.waiting_confirmation = 1;
            }
            else
                e->issued = Issue(p, e);
            if (!Running())
                return;
            all_done = false;
            continue;
        }
        e->done = mission.mode == MISSION_DRY_RUN
                      ? (p[3] == 8 ? confirmed
                                   : now - e->issued_ms >=
                                         (p[3] == 3 || p[3] == 4 || p[3] == 5 ? U32(p + 16) : 300U))
                      : Reached(p, e);
        if (!Running())
            return;
        if (!e->done)
            all_done = false;
    }
    if (all_done)
    {
        mission.completed_steps += batch_end - mission.step;
        mission.step = batch_end;
        batch_active = false;
        confirmed = false;
        mission.waiting_confirmation = 0;
    }
}
static unsigned StepDevice(const uint8_t *p)
{
    return p[3] == 1 || p[3] == 7   ? p[4]
           : p[3] == 2 || p[3] == 6 ? 1U
           : p[3] == 3              ? 7U
           : p[3] == 5              ? 8U
                                    : 0U;
}
static bool ValidBatches(const Group *g)
{
    uint32_t devices = 0;
    if (g->count && g->raw[0][29])
        return false;
    for (unsigned i = 0; i < g->count; ++i)
    {
        const uint8_t *p = g->raw[i];
        if (p[29] > 1U)
            return false;
        if (!p[29])
            devices = 0;
        /* Confirmation is a separate barrier, never hidden inside a moving batch. */
        if (p[3] == 8 && (p[29] || (i + 1U < g->count && g->raw[i + 1U][29])))
            return false;
        unsigned device = StepDevice(p);
        if (device && (devices & (1U << device)))
            return false;
        if (device)
            devices |= 1U << device;
    }
    return true;
}
void Mission_OnRing(uint16_t event_id, uint8_t color)
{
    if (!Running() || !Color(color))
        return;
    if (ring_seen)
    {
        uint16_t delta = (uint16_t)(event_id - last_ring);
        if (delta == 0 || delta >= 32768U)
        {
            ++mission.duplicates;
            return;
        }
    }
    ring_seen = true;
    last_ring = event_id;
    mission.ring_seq = event_id;
    if (mission.state != MISSION_ROUTE_PICK && mission.state != MISSION_ROUTE_DROP)
        return;
    ++mission.rings;
    ++mission.events;
    if (mission.rings == 2U)
        Phase(1);
    else if (mission.rings == 4U)
        Phase(4);
}
static bool Stationary(void)
{
    if (mission.mode == MISSION_DRY_RUN)
        return true;
    for (unsigned i = 0; i < 6; i++)
        if (!zdt42_status[i].online || HAL_GetTick() - zdt42_status[i].updated_ms >= 1200U ||
            abs(zdt42_status[i].speed_rpm) > 1)
            return false;
    return true;
}
void Mission_Update(void)
{
    if (Running() && mission.mode != MISSION_DRY_RUN && dm4310.safety_fault)
    {
        Mission_Stop(3U);
        return;
    }

    /* LineFollow_Update always parses; its armed gate alone controls motion.
     * Do not discard split UART frames while monitoring a paused chassis. */
    if (robot_can.disable_latched)
    {
        stop_mask = 0;
        if (Running())
            Mission_Stop(1);
        return;
    }
    if (stop_mask)
    {
        for (unsigned i = 0; i < 3; i++)
            if (stop_mask & (1U << i))
            {
                bool sent = i < 2 ? Zdt42_Request(ZDT42_STOP, (uint8_t)(5 + i), 0, 0, 0)
                                  : HiwonderServo_Request(HIWONDER_STOP, 7 + i - 2, 0, 0) == 1;
                if (sent)
                    stop_mask &= ~(1U << i);
            }
    }
    if (!Running())
        return;
    uint32_t now = HAL_GetTick();
    if (robot_can.disable_latched)
    {
        Mission_Stop(1);
        return;
    }
    if (mission.mode != MISSION_K230 && now - heartbeat >= 2000U)
    {
        Mission_Stop(2);
        return;
    }
    if (mission.state == MISSION_PREPARE || mission.state == MISSION_ACT ||
        mission.state == MISSION_TEST_GROUP)
    {
        StepGroup();
        return;
    }
    if (mission.state == MISSION_ALIGN)
    {
        if (now - entered >= 30000U)
        {
            Mission_Stop(7);
            return;
        }
        if (block_vision.phase != 2 || now - block_vision.last_frame_ms >= 500U || !Stationary())
        {
            stable = false;
            return;
        }
        if (!stable)
        {
            stable = true;
            stable_since = now;
        }
        if (now - stable_since < 250U)
            return;
        uint32_t color = block_vision.color;
        if (mission.phase <= 3)
        {
            for (unsigned i = 0; i < 3; i++)
                if (mission.inventory[i] == color)
                {
                    Mission_Stop(6);
                    return;
                }
            picked_color = (uint8_t)color;
        }
        if (mission.phase >= 4 && color != mission.target)
        {
            Mission_Stop(6);
            return;
        }
        BlockVision_SetEnabled(false);
        BeginGroup((mission.phase - 1U) * 2U + 1U, MISSION_ACT);
        return;
    }
    if (mission.state == MISSION_ROUTE_PICK || mission.state == MISSION_ROUTE_DROP)
    {
        if (mission.mode != MISSION_DRY_RUN && !Chassis_IsReady())
        {
            Mission_Stop(3);
            return;
        }
        if (mission.mode != MISSION_DRY_RUN && now - entered >= 3000U &&
            now - line_follow.last_frame_ms >= 2000U)
        {
            Mission_Stop(8);
            return;
        }
        if (now - entered >= 120000U)
            Mission_Stop(9);
    }
}
int8_t Mission_Command(uint8_t action, const uint8_t p[32])
{
    uint32_t now = HAL_GetTick();
    if (action == 27)
    {
        if (Mission_IsActive())
            return -30;
        unsigned group = p[1], index = p[2], type = p[3];
        if (group >= MISSION_GROUPS)
            return -1;
        Group *g = &groups[group];
        if (type == 0)
        {
            uint32_t count = U32(p + 24);
            if (count > MISSION_STEPS)
                return -1;
            memset(g, 0, sizeof(*g));
            g->count = (uint8_t)count;
        }
        else if (type == 255)
        {
            if (g->received != (uint16_t)((1U << g->count) - 1U))
                return -21;
            if (!ValidBatches(g))
                return -1;
            g->ready = true;
            queried_group = group;
        }
        else
        {
            if (index >= g->count || !ValidStep(p))
                return -1;
            memcpy(g->raw[index], p, 32);
            g->received |= (uint16_t)(1U << index);
            g->ready = false;
        }
        mission.profile_mask = 0;
        for (unsigned i = 0; i < MISSION_GROUPS; i++)
            if (groups[i].ready)
                mission.profile_mask |= 1U << i;
        mission.profile_hash = Hash();
        return 1;
    }
    if (action == 28)
    {
        if (!Running() || mission.mode == MISSION_K230 || U32(p + 24) != mission.run_id)
            return -22;
        if (p[1] == 1)
        {
            int32_t error = (int32_t)U32(p + 8);
            if (error < -320 || error > 320 || p[12] > 3)
                return -1;
            LineFollow_Inject((int16_t)error, p[12]);
            return 1;
        }
        if (p[1] == 2)
        {
            if (!Color(p[4]))
                return -1;
            Mission_OnRing((uint16_t)U32(p + 8), p[4]);
            return 1;
        }
        if (p[1] == 3)
        {
            int32_t dx = (int32_t)U32(p + 8), dy = (int32_t)U32(p + 12), deg = (int32_t)U32(p + 16);
            if (dx < -2000 || dx > 2000 || dy < -2000 || dy > 2000 || deg < -18000 || deg > 18000)
                return -1;
            return BlockVision_Inject(p[2], p[3], (int16_t)dx, (int16_t)dy, (int16_t)deg, p[20],
                                      p[21])
                       ? 1
                       : -22;
        }
        return -1;
    }
    if (action != 26)
        return -1;
    unsigned op = p[1];
    if (op == 0)
    {
        Mission_Stop(0);
        return 1;
    }
    if (op == 4)
    {
        heartbeat = now;
        return 1;
    }
    if (op == 5)
    {
        if (!mission.waiting_confirmation)
            return -22;
        confirmed = true;
        return 1;
    }
    if (op == 11)
    {
        if (p[2] >= MISSION_GROUPS)
            return -1;
        queried_group = p[2];
        return 1;
    }
    if (Mission_IsActive() || robot_can.disable_latched)
        return -30;
    if (op == 8)
    {
        memset(groups, 0, sizeof(groups));
        mission.profile_mask = mission.profile_hash = 0;
        return 1;
    }
    if (op == 9)
    {
        float speed = F32(p + 8);
        if (!isfinite(speed) || speed <= 0)
            return -1;
        mission.line_speed = speed;
        return 1;
    }
    if (op == 10)
    {
        float speed = F32(p + 8);
        if (!isfinite(speed) || speed <= 0)
            return -1;
        if (!Chassis_IsReady())
            return -23;
        PauseVision();
        mission.line_speed = speed;
        mission.fault = 0;
        mission.mode = 0;
        mission.phase = 0;
        mission.waiting_confirmation = 0;
        LineFollow_SetSession(0);
        LineFollow_SetSimulated(false);
        (void)LineFollow_SetSpeed(speed);
        LineFollow_Start();
        robot_can.vision_enabled = 1;
        State(MISSION_IDLE);
        return 1;
    }
    if (op < 1 || op > 7)
        return -1;
    uint32_t mode = op <= 3 ? op : op == 7 ? MISSION_DRY_RUN : MISSION_INJECT_HARDWARE;
    if (op > 3 && op != 6 && op != 7)
        return -1;
    if (op >= 6 && (p[2] >= MISSION_GROUPS || !groups[p[2]].ready || !groups[p[2]].count))
        return -21;
    if (op >= 6 && (p[4] > 2 || (p[4] && p[5] >= groups[p[2]].count)))
        return -1;
    unsigned selected_first = 0U, selected_end = 0U;
    if (op >= 6)
    {
        selected_end = groups[p[2]].count;
        if (p[4])
        {
            selected_first = p[5];
            selected_end = selected_first + 1U;
            if (p[4] == 2U)
            {
                while (selected_first && groups[p[2]].raw[selected_first][29])
                    --selected_first;
                while (selected_end < groups[p[2]].count && groups[p[2]].raw[selected_end][29])
                    ++selected_end;
            }
        }
    }
    if (mode != MISSION_DRY_RUN)
    {
        if (p[3] != 0xA5)
            return -24;
        if (op <= 3 && (mission.profile_mask != 4095U || U32(p + 8) != mission.profile_hash))
            return -21;
        if (op <= 3)
        {
            for (unsigned i = 1; i < MISSION_GROUPS; i += 2)
                if (groups[i].count == 0)
                    return -21;
            if (!Chassis_IsReady() || !AxisReady(5) || !AxisReady(6) || !DmReady() ||
                !ServoReady(7) || !Gripper_IsReady())
                return -23;
        }
        unsigned first = op >= 6 ? p[2] : 0U, last = op >= 6 ? (unsigned)p[2] + 1U : MISSION_GROUPS;
        for (unsigned g = first; g < last; g++)
            for (unsigned i = op >= 6 ? selected_first : 0;
                 i < (op >= 6 ? selected_end : groups[g].count); i++)
                if (!StepReady(groups[g].raw[i]))
                    return -23;
    }
    PauseVision();
    mission.mode = mode;
    mission.rings = 0;
    mission.ring_seq = 0;
    mission.phase = 0;
    mission.fault = 0;
    mission.completed_steps = 0;
    for (unsigned i = 0; i < 3; i++)
        mission.inventory[i] = 0;
    mission.started_ms = heartbeat = now;
    mission.run_id = U32(p + 12) ? U32(p + 12) : mission.run_id + 1U;
    ring_seen = false;
    confirmed = false;
    LineFollow_SetSession(mission.run_id);
    BlockVision_SetSession(mission.run_id);
    LineFollow_SetSimulated(mode != MISSION_K230);
    if (op >= 6)
    {
        BeginGroup(p[2], MISSION_TEST_GROUP);
        if (p[4])
        {
            mission.step = selected_first;
            mission.group_count = selected_end;
        }
    }
    else
        Route(false);
    return 1;
}

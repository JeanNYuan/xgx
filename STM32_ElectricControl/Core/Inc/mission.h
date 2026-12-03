#ifndef ROBOT_MISSION_H
#define ROBOT_MISSION_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#define MISSION_GROUPS 12U
#define MISSION_STEPS 16U
enum
{
    MISSION_IDLE,
    MISSION_ROUTE_PICK,
    MISSION_PREPARE,
    MISSION_ALIGN,
    MISSION_ACT,
    MISSION_ROUTE_DROP,
    MISSION_DONE,
    MISSION_FAULT,
    MISSION_STOPPED,
    MISSION_TEST_GROUP
};
enum
{
    MISSION_DRY_RUN = 1,
    MISSION_INJECT_HARDWARE = 2,
    MISSION_K230 = 3
};
typedef struct
{
    uint32_t state, mode, rings, ring_seq, phase, group, step, fault;
    uint32_t profile_mask, profile_hash, inventory[3], target, run_id;
    uint32_t events, duplicates, started_ms, waiting_confirmation, group_count, completed_steps;
    float line_speed;
} MissionStatus;
extern volatile MissionStatus mission;
void Mission_Init(void);
uint32_t Mission_GroupHash(uint32_t group);
uint32_t Mission_QueriedGroup(void);
void Mission_InvalidateGimbalGroups(void);
void Mission_Update(void);
bool Mission_IsActive(void);
void Mission_Stop(uint32_t reason);
void Mission_OnRing(uint16_t event_id, uint8_t color);
/* Actions 26 control, 27 transactional group upload, 28 simulated input. */
int8_t Mission_Command(uint8_t action, const uint8_t payload[32]);
#endif

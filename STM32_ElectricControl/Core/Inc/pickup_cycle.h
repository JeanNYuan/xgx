#ifndef PICKUP_CYCLE_H
#define PICKUP_CYCLE_H
#include <stdbool.h>
#include <stdint.h>

enum
{
    PICKUP_IDLE,
    PICKUP_STORE,
    PICKUP_PLACE,
    PICKUP_DONE,
    PICKUP_FAULT,
    PICKUP_BOOT,
    PICKUP_WAIT_TRAY_HEIGHT
};
typedef struct
{
    uint32_t state, step, count, issued, fault, wait_ms, inventory;
    float ring_gimbal_rad;
    int32_t ring_extension_pulses;
} PickupCycleStatus;
extern volatile PickupCycleStatus pickup_cycle;
bool PickupCycle_StartBootPose(void);
bool PickupCycle_StartStore(void);
bool PickupCycle_StartPlace(void);
void PickupCycle_Update(void);
void PickupCycle_Cancel(void);
#endif

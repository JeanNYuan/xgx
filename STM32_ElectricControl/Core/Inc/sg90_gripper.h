#ifndef SG90_GRIPPER_H
#define SG90_GRIPPER_H
#include <stdbool.h>
#include <stdint.h>
#define GRIPPER_CLOSE_US 1600U
#define GRIPPER_OPEN_US 2500U
typedef struct
{
    uint32_t initialized, enabled, pulse_us, target_us, close_us, open_us;
    uint32_t moving, remaining_ms, completed, commands, errors, fault, latched;
} GripperStatus;
extern volatile GripperStatus gripper;
/* op: 1 custom pulse, 2 close, 3 open, 4 disable PWM, 5 hold current pulse.
   State is a local PWM command estimate, never servo position feedback. */
void Gripper_Init(void);
void Gripper_Update(void);
bool Gripper_IsReady(void);
int32_t Gripper_Command(uint32_t op, uint32_t pulse_us, uint32_t duration_ms);
void Gripper_Hold(void);
void Gripper_LatchDisable(void);
#endif

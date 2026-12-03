/* RESERVED: not in the Keil source list, main loop, command dispatcher or HTML entry.
 * Enable only after the user requests integration and physical sign checks. */
#ifndef POLAR_ALIGN_H
#define POLAR_ALIGN_H
#include <stdbool.h>
#include <stdint.h>
typedef struct
{
    uint32_t state, fault, configured, moves;
    float theta_gain, extension_gain, max_angle_rad, max_pulses, observation_height_deg;
    float goal_rad;
    int32_t goal_pulses, dx, dy;
} PolarAlignStatus;
/* state:0 idle,1 aligning,2 centered/holding,3 stopped by fault.
 * Image servo: dx -> signed rad increment; dy -> signed pulse increment.
 * No metric radius is required. This does not infer world coordinates. */
extern volatile PolarAlignStatus polar_align;
int32_t PolarAlign_Command(const uint8_t payload[32]);
void PolarAlign_Update(void);
void PolarAlign_Stop(void);
#endif

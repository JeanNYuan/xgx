#ifndef DM_TRAJECTORY_H
#define DM_TRAJECTORY_H
#include <stdbool.h>
#include <stdint.h>

/* Reference trajectory, independent of CAN and motor feedback. All units SI.
   Retargeting brakes the current reference to rest before the next move. */
typedef struct { float duration_s, acceleration; } DmTrajectorySegment;
typedef struct {
    float start_position, start_velocity, goal, velocity_limit;
    float total_s, elapsed_s;
    uint32_t count;
    DmTrajectorySegment segment[4];
} DmTrajectory;
bool DmTrajectory_Build(DmTrajectory *plan, float position, float velocity,
                        float goal, float velocity_limit, float acceleration);
void DmTrajectory_Sample(const DmTrajectory *plan, float time_s,
                         float *position, float *velocity);
#endif

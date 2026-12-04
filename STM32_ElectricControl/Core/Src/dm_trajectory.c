#include "dm_trajectory.h"
#include <math.h>
#include <string.h>

static void Add(DmTrajectory *plan, float seconds, float acceleration)
{
    if (seconds <= 0.0f) return;
    plan->segment[plan->count++] = (DmTrajectorySegment){seconds, acceleration};
    plan->total_s += seconds;
}

bool DmTrajectory_Build(DmTrajectory *plan, float position, float velocity,
                        float goal, float limit, float acceleration)
{
    if (!plan || !isfinite(position) || !isfinite(velocity) || !isfinite(goal) ||
        !isfinite(limit) || !isfinite(acceleration) || limit <= 0.0f ||
        acceleration < 0.01f || acceleration > 1000.0f ||
        fabsf(position) > 12.5f || fabsf(goal) > 12.5f) return false;
    DmTrajectory next = {0};
    next.start_position = position; next.start_velocity = velocity;
    next.goal = goal; next.velocity_limit = limit;
    /* Preserve position/velocity continuity. The initial braking endpoint must
       also remain within the motor's representable position range. */
    if (velocity != 0.0f) {
        float seconds = fabsf(velocity) / acceleration;
        float stopped = position + 0.5f * velocity * seconds;
        if (!isfinite(stopped) || fabsf(stopped) > 12.5f) return false;
        Add(&next, seconds, velocity > 0.0f ? -acceleration : acceleration);
        position = stopped;
    }
    float distance = fabsf(goal - position);
    float direction = goal >= position ? 1.0f : -1.0f;
    float peak = fminf(limit, sqrtf(acceleration * distance));
    if (peak > 0.0f) {
        float ramp_s = peak / acceleration;
        float cruise_s = fmaxf(0.0f, distance / peak - ramp_s);
        Add(&next, ramp_s, direction * acceleration);
        Add(&next, cruise_s, 0.0f);
        Add(&next, ramp_s, -direction * acceleration);
    }
    if (!isfinite(next.total_s)) return false;
    *plan = next;
    return true;
}

void DmTrajectory_Sample(const DmTrajectory *plan, float time_s,
                         float *position, float *velocity)
{
    float p = plan->start_position, v = plan->start_velocity;
    if (time_s >= plan->total_s) { *position = plan->goal; *velocity = 0.0f; return; }
    float left = fmaxf(time_s, 0.0f);
    for (uint32_t i = 0; i < plan->count && left > 0.0f; ++i) {
        float dt = fminf(left, plan->segment[i].duration_s);
        float a = plan->segment[i].acceleration;
        p += v * dt + 0.5f * a * dt * dt;
        v += a * dt;
        left -= dt;
    }
    *position = p; *velocity = v;
}

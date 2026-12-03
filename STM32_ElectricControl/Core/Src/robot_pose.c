#include "stm32f4xx_hal.h"
#include "robot_pose.h"
#include "dm4310.h"
#include "zdt42_can.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
RobotLinearAxis robot_linear_axis[2];
bool RobotPose_ConfigureAxis(uint32_t address, uint32_t ppr, float scale, float value,
                             float degrees)
{
    if ((address != 5U && address != 6U) || ppr == 0U || ppr > 1000000U || !isfinite(scale) ||
        scale == 0.0f || !isfinite(value) || !isfinite(degrees) || (address == 6U && value < 0.0f))
        return false;
    robot_linear_axis[address - 5U] = (RobotLinearAxis){1U, ppr, scale, value, degrees};
    return true;
}
static bool Linear(uint32_t address, float *value)
{
    const RobotLinearAxis *c = &robot_linear_axis[address - 5U];
    const volatile Zdt42Status *s = &zdt42_status[address - 1U];
    if (!c->calibrated || !s->online || HAL_GetTick() - s->updated_ms >= 1200U)
        return false;
    *value = c->reference_mm + (s->position_deg - c->reference_deg) * c->mm_per_rev / 360.0f;
    return isfinite(*value) && (address != 6U || *value >= 0.0f);
}
void RobotPose_Get(RobotPose *p)
{
    memset(p, 0, sizeof(*p));
    if (dm_world.valid && dm4310.online && HAL_GetTick() - dm4310.updated_ms < 500U)
    {
        p->theta_deg = Dm4310_WorldDegrees(dm4310.position_rad);
        p->flags |= 1U;
    }
    if (Linear(6U, &p->radius_mm))
        p->flags |= 2U;
    if (Linear(5U, &p->height_mm))
        p->flags |= 4U;
    if ((p->flags & 3U) == 3U)
    {
        float a = p->theta_deg * 0.0174532925199433f;
        p->x_mm = p->radius_mm * cosf(a);
        p->y_mm = p->radius_mm * sinf(a);
    }
}
static bool Pulses(uint32_t address, float mm, int32_t *out)
{
    const RobotLinearAxis *c = &robot_linear_axis[address - 5U];
    if (!c->calibrated || !isfinite(mm) || (address == 6U && mm < 0.0f))
        return false;
    double value =
        ((double)c->reference_deg / 360.0 + ((double)mm - c->reference_mm) / c->mm_per_rev) *
        c->pulses_per_rev;
    if (!isfinite(value) || value < -2147483648.0 || value > 2147483647.0)
        return false;
    *out = (int32_t)llround(value);
    return true;
}
bool RobotPose_AxisTarget(uint32_t address, float mm, int32_t *pulses, float *degrees)
{
    if ((address != 5U && address != 6U) || !pulses || !degrees || !Pulses(address, mm, pulses))
        return false;
    *degrees = (float)((double)*pulses * 360.0 / robot_linear_axis[address - 5U].pulses_per_rev);
    return isfinite(*degrees);
}
bool RobotPose_ToTargets(float r, float theta, float z, RobotPolarTargets *out)
{
    RobotPolarTargets t;
    if (!out || !Dm4310_WorldToPosition(theta, &t.dm_rad) || !Pulses(5U, z, &t.pulses5) ||
        !Pulses(6U, r, &t.pulses6))
        return false;
    *out = t;
    return true; /* Calculation only: caller schedules/validates physical moves. */
}
void RobotPose_Send(UART_HandleTypeDef *uart)
{
    RobotPose p;
    RobotPose_Get(&p);
    char r[24] = "?", a[24] = "?", z[24] = "?", q[24] = "?", line[128];
    if (p.flags & 1U)
    {
        (void)snprintf(a, sizeof(a), "%.3f", (double)p.theta_deg);
        (void)snprintf(q, sizeof(q), "%.5f", (double)dm4310.position_rad);
    }
    if (p.flags & 2U)
        (void)snprintf(r, sizeof(r), "%.3f", (double)p.radius_mm);
    if (p.flags & 4U)
        (void)snprintf(z, sizeof(z), "%.3f", (double)p.height_mm);
    int n =
        snprintf(line, sizeof(line), "$POSE,%lu,%s,%s,%s,%s\n", (unsigned long)p.flags, r, a, z, q);
    if (uart && n > 0 && (unsigned)n < sizeof(line))
        (void)HAL_UART_Transmit(uart, (uint8_t *)line, (uint16_t)n, 20U);
}

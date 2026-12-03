#ifndef ROBOT_POSE_H
#define ROBOT_POSE_H
#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"
typedef struct
{
    uint32_t calibrated, pulses_per_rev;
    float mm_per_rev, reference_mm, reference_deg;
} RobotLinearAxis;
typedef struct
{
    uint32_t flags;
    float radius_mm, theta_deg, height_mm, x_mm, y_mm;
} RobotPose;
typedef struct
{
    int32_t pulses5, pulses6;
    float dm_rad;
} RobotPolarTargets;
extern RobotLinearAxis robot_linear_axis[2]; /* [0]=5 height; [1]=6 radius */
bool RobotPose_ConfigureAxis(uint32_t address, uint32_t ppr, float mm_per_rev, float reference_mm,
                             float reference_deg);
void RobotPose_Get(
    RobotPose *pose); /* flags bit0 angle,bit1 radius,bit2 height are fresh/calibrated */
bool RobotPose_AxisTarget(uint32_t address, float mm, int32_t *pulses, float *degrees);
bool RobotPose_ToTargets(float radius_mm, float theta_deg, float height_mm, RobotPolarTargets *out);
void RobotPose_Send(UART_HandleTypeDef *uart);
#endif

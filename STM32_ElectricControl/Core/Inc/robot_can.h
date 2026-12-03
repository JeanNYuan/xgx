#ifndef ROBOT_CAN_H
#define ROBOT_CAN_H
#include "stm32f4xx_hal.h"

/* Write arguments first, request last. Requests are consumed exactly once. */
typedef enum {
    ROBOT_IDLE = 0,
    ROBOT_ZDT_ENABLE = 1,
    ROBOT_ZDT_DISABLE = 2,
    ROBOT_GANTRY_RELATIVE = 3,
    ROBOT_GANTRY_ABSOLUTE = 4,
    ROBOT_DM_ENABLE = 5,
    ROBOT_DM_POSITION = 6,
    ROBOT_DM_DISABLE = 7,
    ROBOT_DISABLE_ALL = 8,
    ROBOT_CHASSIS_VELOCITY = 9,
    ROBOT_CHASSIS_STOP = 10,
    ROBOT_MANUAL_MODE = 11,
    ROBOT_VISION_MODE = 12,
    ROBOT_PID_GAINS = 13,
    ROBOT_BLOCK_MODE = 14,   /* 启用物块对位：停巡线，USART2 接管 */
    ROBOT_BLOCK_EXIT = 15,   /* 退出物块对位：回巡线模式 */
    ROBOT_STRAFE_TRIM = 16,
    ROBOT_DM_ROUTE = 17,
    ROBOT_GANTRY_INCREMENT = 18,
    ROBOT_MOTION_CONFIG = 19,
    ROBOT_SERVO_MOVE = 20,
    ROBOT_SERVO_ENABLE = 21,
    ROBOT_SERVO_UNLOAD = 22,
    ROBOT_SERVO_STOP = 23,
    ROBOT_SERVO_READ = 24,
    ROBOT_SERVO_POSITION_MODE = 25,
    ROBOT_GRIPPER = 29,
    ROBOT_DM_SET_ZERO = 30,
    ROBOT_CONTROL_MODE = 32,
    ROBOT_DM_WORLD_POSITION = 33,
    ROBOT_DM_WORLD_CONFIG = 34,
    ROBOT_LINEAR_CONFIG = 35
} RobotRequest;
typedef struct {
    uint32_t address, speed_rpm, acceleration;
    int32_t position_pulses;
    float gimbal_rad, gimbal_speed_rad_s;
    float chassis_vx, chassis_vy, chassis_omega;
    RobotRequest request;
    int32_t accepted;
    uint32_t commands;
    uint32_t vision_enabled;
    uint32_t disable_latched;
    float strafe_trim[6];
    uint32_t servo_position, servo_duration_ms;
    uint32_t gripper_operation, gripper_pulse_us, gripper_duration_ms;
} RobotCanCommand;
extern volatile RobotCanCommand robot_can;
void RobotCan_Init(void);
void RobotCan_Poll(void);
void RobotCan_ReleaseManualChassis(void);
void RobotCan_LatchDisable(void);
#endif

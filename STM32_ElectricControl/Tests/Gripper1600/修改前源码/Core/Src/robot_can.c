#include "robot_can.h"
#include "can.h"
#include "chassis.h"
#include "dm4310.h"
#include "robot_pose.h"
#include "hiwonder_servo.h"
#include "sg90_gripper.h"
#include "zdt42_can.h"
#include <math.h>
#include <stdlib.h>
#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "block_vision.h"
#include "mission.h"
#include "control_mode.h"
#endif

volatile RobotCanCommand robot_can = {
    .address = 5U, .speed_rpm = 350U, .acceleration = 250U, .position_pulses = 8000,
    .gimbal_rad = -2.0f, .gimbal_speed_rad_s = 10.0f,
    .servo_position = 583U, .servo_duration_ms = 10U,
    .gripper_operation = 2U, .gripper_pulse_us = 1500U, .gripper_duration_ms = 20U
};
static bool latched;
static bool manual_chassis;
static uint32_t last_chassis_ms;
void RobotCan_ReleaseManualChassis(void){manual_chassis=false;}

static void TakeManualControl(void)
{
#if defined(ZDT42_VISION_TARGET)
    ControlMode_Release();
    if (BlockVision_IsEnabled())
    {
        BlockVision_SetEnabled(false);
        /* Cancel the vision axis before a new manual position command. */
        (void)Zdt42_Request(ZDT42_STOP, 6U, 0, 0, 0U);
    }
#endif
    robot_can.vision_enabled = 0U;
    manual_chassis = false;
    Chassis_Stop();
}

void RobotCan_Init(void)
{
    (void)Dm4310_Init(&hcan2);
#if defined(ZDT42_VISION_TARGET)
    robot_can.vision_enabled = 0U; /* Explicit mode entry; boot stays manual. */
#endif
}

void RobotCan_LatchDisable(void)
{
#if defined(ZDT42_VISION_TARGET)
    if(Mission_IsActive()) Mission_Stop(1);
    ControlMode_Release();
#endif
    latched = true;
    robot_can.disable_latched = 1U;
    robot_can.request = ROBOT_IDLE;
    Chassis_LatchDisable();
    Dm4310_LatchDisable();
    HiwonderServo_LatchDisable();
    Gripper_LatchDisable();
}

void RobotCan_Poll(void)
{
#if defined(ZDT42_VISION_TARGET)
    if(Mission_IsActive()) manual_chassis=false;
#endif
    RobotRequest request = robot_can.request;
    robot_can.request = ROBOT_IDLE;
    if (request != ROBOT_IDLE)
    {
        bool accepted = false;
        ++robot_can.commands;
        uint32_t address = robot_can.address;
        uint32_t rpm = robot_can.speed_rpm;
        uint32_t acc = robot_can.acceleration;
        if (request == ROBOT_DISABLE_ALL)
        {
            RobotCan_LatchDisable();
            accepted = true;
        }
        else if (!latched)
        {
            /* Manual mechanisms must not compete with either vision controller.
               The host sends MANUAL first; direct debugger requests also work. */
            if ((request >= ROBOT_ZDT_ENABLE && request <= ROBOT_DM_DISABLE) ||
                request == ROBOT_MANUAL_MODE || request == ROBOT_CHASSIS_STOP || request == ROBOT_GANTRY_INCREMENT ||
                (request >= ROBOT_SERVO_MOVE && request <= ROBOT_SERVO_STOP) ||
                request == ROBOT_SERVO_POSITION_MODE || request == ROBOT_GRIPPER || request == ROBOT_DM_SET_ZERO || request == ROBOT_DM_WORLD_POSITION || request == ROBOT_DM_WORLD_CONFIG ||
                (request == ROBOT_CHASSIS_VELOCITY && robot_can.vision_enabled))
                TakeManualControl();
            switch (request)
            {
                case ROBOT_ZDT_ENABLE:
                case ROBOT_ZDT_DISABLE:
                    /* Gantry enable is explicit; chassis manages addresses 1..4. */
                    if (address >= 5U && address <= 6U)
                    {
                        accepted = Zdt42_Request(request == ROBOT_ZDT_ENABLE ? ZDT42_ENABLE :
                                                 ZDT42_DISABLE, (uint8_t)address, 0, 0, 0U);
                    }
                    break;
                case ROBOT_GANTRY_RELATIVE:
                case ROBOT_GANTRY_ABSOLUTE:
                case ROBOT_GANTRY_INCREMENT:
                    if (address >= 5U && address <= 6U && rpm > 0U && rpm <= 3000U && acc <= 255U)
                    {
                        const volatile Zdt42Status *axis = &zdt42_status[address - 1U];
                        /* Report readiness before accepting a queued move; otherwise
                           the UART ACK could say accepted while Submit rejects it. */
                        if (!axis->online || HAL_GetTick() - axis->updated_ms >= 1200U)
                        {
                            robot_can.accepted = -4;
                            Dm4310_Poll();
                            return;
                        }
                        if ((axis->motor_flags & (ZDT42_MOTOR_ENABLED | ZDT42_MOTOR_STALL_FLAGS)) != ZDT42_MOTOR_ENABLED)
                        {
                            robot_can.accepted = -5;
                            Dm4310_Poll();
                            return;
                        }
                        accepted = Zdt42_Request(request == ROBOT_GANTRY_INCREMENT ? ZDT42_MOVE_INCREMENT :
                                                 request == ROBOT_GANTRY_RELATIVE ? ZDT42_MOVE_RELATIVE : ZDT42_MOVE_ABSOLUTE,
                                                 (uint8_t)address, (int32_t)rpm,
                                                 robot_can.position_pulses, (uint8_t)acc);
                    }
                    break;
                case ROBOT_GRIPPER:
                    robot_can.accepted=Gripper_Command(robot_can.gripper_operation,robot_can.gripper_pulse_us,robot_can.gripper_duration_ms);
                    Dm4310_Poll();return;
                case ROBOT_SERVO_MOVE:
                case ROBOT_SERVO_ENABLE:
                case ROBOT_SERVO_UNLOAD:
                case ROBOT_SERVO_STOP:
                case ROBOT_SERVO_READ:
                case ROBOT_SERVO_POSITION_MODE:
                    if(address!=7U){robot_can.accepted=-11;Dm4310_Poll();return;}
                    robot_can.accepted = HiwonderServo_Request(
                        (HiwonderAction)(request - ROBOT_SERVO_MOVE + HIWONDER_MOVE),
                        address, robot_can.servo_position, robot_can.servo_duration_ms);
                    Dm4310_Poll();
                    return;
                case ROBOT_DM_SET_ZERO:
                    robot_can.accepted=Dm4310_SetZero();
#if defined(ZDT42_VISION_TARGET)
                    if(robot_can.accepted==1)Mission_InvalidateGimbalGroups();
#endif
                    Dm4310_Poll();return;
                case ROBOT_DM_ENABLE: accepted = Dm4310_Enable(); break;
                case ROBOT_DM_WORLD_CONFIG:
                    robot_can.accepted=Dm4310_SetWorldConfig(robot_can.gimbal_rad,robot_can.gimbal_speed_rad_s,robot_can.chassis_vx);Dm4310_Poll();return;
                case ROBOT_LINEAR_CONFIG:
                    if(address==5U||address==6U){const volatile Zdt42Status*s=&zdt42_status[address-1U];if(s->online&&HAL_GetTick()-s->updated_ms<1200U&&abs(s->speed_rpm)<=1&&robot_can.position_pulses>0)accepted=RobotPose_ConfigureAxis(address,(uint32_t)robot_can.position_pulses,robot_can.gimbal_rad,robot_can.gimbal_speed_rad_s,robot_can.chassis_vx);}
                    break;
                case ROBOT_DM_WORLD_POSITION:
                    accepted=Dm4310_SetWorldPosition(robot_can.gimbal_rad,robot_can.gimbal_speed_rad_s);break;
                case ROBOT_DM_POSITION:
                    accepted = Dm4310_SetPosition(robot_can.gimbal_rad, robot_can.gimbal_speed_rad_s);
                    break;
                case ROBOT_DM_DISABLE: accepted = Dm4310_Disable(); break;
                case ROBOT_CHASSIS_VELOCITY:
                {
#if defined(ZDT42_VISION_TARGET)
                    /* Disable once at takeover. Repeatedly stopping here would
                       reset the soft-start on every UART velocity heartbeat. */
                    if (BlockVision_IsEnabled()) BlockVision_SetEnabled(false);
#endif
                    ChassisVelocity velocity = {robot_can.chassis_vx, robot_can.chassis_vy,
                                                robot_can.chassis_omega};
                    if (Chassis_SetVelocity(&velocity))
                    {
                        manual_chassis = true;
                        last_chassis_ms = HAL_GetTick();
                        accepted = true;
                    }
                    else
                    {
                        manual_chassis = false;
                        Chassis_Stop();
                        robot_can.accepted = -6; /* Invalid/unrepresentable wheel speed. */
                        Dm4310_Poll();
                        return;
                    }
                    break;
                }
                case ROBOT_MANUAL_MODE:
#if defined(ZDT42_VISION_TARGET) && BLOCK_ONLY_TEST
                    BlockVision_SetEnabled(false);   /* 退出物块视觉，避免每帧停车冲突 */
#endif
                    robot_can.vision_enabled = 0U;
                    manual_chassis = false;
                    Chassis_Stop();
                    accepted = true;
                    break;
                case ROBOT_STRAFE_TRIM:
                    if (address == 1U || address == 2U)
                        accepted = Chassis_SetStrafeTrim((uint8_t)(address - 1U), (const float *)robot_can.strafe_trim);
                    break;
                case ROBOT_MOTION_CONFIG:
                    accepted = Chassis_SetMotionConfig((const float *)robot_can.strafe_trim);
                    break;
                case ROBOT_DM_ROUTE:
                    if (address == 1U || address == 2U)
                        accepted = Dm4310_SetSpecialId(address == 1U ? DM4310_CAN_ID : 0x100U + DM4310_CAN_ID);
                    break;
                case ROBOT_VISION_MODE:
#if defined(ZDT42_VISION_TARGET) && !BLOCK_ONLY_TEST
                    TakeManualControl(); /* Stop block alignment/axis before line following. */
                    LineFollow_Start();
                    ControlMode_Claim(CONTROL_LINE);
                    robot_can.vision_enabled = 1U;
                    accepted = true;
#else
                    /* BLOCK_ONLY_TEST：不启用巡线，继续单独测物块对齐 */
#endif
                    break;
                case ROBOT_PID_GAINS:
#if defined(ZDT42_VISION_TARGET)
                    accepted = LineFollow_SetGains(robot_can.chassis_vx, robot_can.chassis_vy,
                                                    robot_can.chassis_omega);
#endif
                    break;
                case ROBOT_CHASSIS_STOP: manual_chassis = false; Chassis_Stop(); accepted = true; break;
                case ROBOT_BLOCK_MODE:
#if defined(ZDT42_VISION_TARGET)
                    robot_can.vision_enabled = 0U;   /* 停巡线，让出底盘 */
                    manual_chassis = false;
                    Chassis_Stop();
                    BlockVision_SetEnabled(true);
                    ControlMode_Claim(CONTROL_ALIGN);
                    accepted = true;
#endif
                    break;
                case ROBOT_BLOCK_EXIT:
#if defined(ZDT42_VISION_TARGET)
#if BLOCK_ONLY_TEST
                    /* 测试模式：不回巡线，重新武装一次低速接近 */
                    BlockVision_SetEnabled(false);
                    BlockVision_SetEnabled(true);
                    ControlMode_Claim(CONTROL_ALIGN);
#else
                    BlockVision_SetEnabled(false);
                    LineFollow_Start();              /* 回巡线 */
                    robot_can.vision_enabled = 1U;
#endif
                    accepted = true;
#endif
                    break;
                default: break;
            }
        }
        robot_can.accepted = accepted ? 1 : -1;
    }
    if (manual_chassis && HAL_GetTick() - last_chassis_ms >= 500U)
    {
        manual_chassis = false;
        Chassis_Stop();
    }
    Dm4310_Poll();
}

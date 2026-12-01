#include "robot_can.h"
#include "can.h"
#include "chassis.h"
#include "dm4310.h"
#include "zdt42_can.h"
#include <math.h>
#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "block_vision.h"
#endif

volatile RobotCanCommand robot_can = {
    .address = 5U, .speed_rpm = 30U, .acceleration = 100U,
    .gimbal_speed_rad_s = 0.5f
};
static bool latched;
static bool manual_chassis;
static uint32_t last_chassis_ms;

void RobotCan_Init(void)
{
    (void)Dm4310_Init(&hcan2);
#if defined(ZDT42_VISION_TARGET)
#if BLOCK_ONLY_TEST
    robot_can.vision_enabled = 0U;   /* 测试模式：上电不进循线，让出底盘给物块 */
#else
    robot_can.vision_enabled = 1U;
#endif
#endif
}

void RobotCan_LatchDisable(void)
{
    latched = true;
    robot_can.disable_latched = 1U;
    robot_can.request = ROBOT_IDLE;
    Chassis_LatchDisable();
    Dm4310_LatchDisable();
}

void RobotCan_Poll(void)
{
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
        else if (!latched && (robot_can.vision_enabled == 0U ||
                             request == ROBOT_MANUAL_MODE || request == ROBOT_PID_GAINS ||
                             request == ROBOT_BLOCK_MODE || request == ROBOT_BLOCK_EXIT))
        {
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
                    if (address >= 5U && address <= 6U && rpm > 0U && rpm <= 3000U && acc <= 255U)
                    {
                        accepted = Zdt42_Request(request == ROBOT_GANTRY_RELATIVE ?
                                                 ZDT42_MOVE_RELATIVE : ZDT42_MOVE_ABSOLUTE,
                                                 (uint8_t)address, (int32_t)rpm,
                                                 robot_can.position_pulses, (uint8_t)acc);
                    }
                    break;
                case ROBOT_DM_ENABLE: accepted = Dm4310_Enable(); break;
                case ROBOT_DM_POSITION:
                    accepted = Dm4310_SetPosition(robot_can.gimbal_rad, robot_can.gimbal_speed_rad_s);
                    break;
                case ROBOT_DM_DISABLE: accepted = Dm4310_Disable(); break;
                case ROBOT_CHASSIS_VELOCITY:
                {
#if defined(ZDT42_VISION_TARGET) && BLOCK_ONLY_TEST
                    /* 独立调试：K230 可能没上电，物块视觉会每帧 Chassis_Stop()
                       把上位机的手动速度覆盖掉。收到速度命令先退出物块视觉。 */
                    BlockVision_SetEnabled(false);
#endif
                    ChassisVelocity velocity = {robot_can.chassis_vx, robot_can.chassis_vy,
                                                robot_can.chassis_omega};
                    if (isfinite(velocity.vx) && isfinite(velocity.vy) && isfinite(velocity.omega) &&
                        fabsf(velocity.vx) <= 600.0f && fabsf(velocity.vy) <= 600.0f &&
                        fabsf(velocity.omega) <= 1.8f)
                    {
                        Chassis_SetVelocity(&velocity);
                        manual_chassis = true;
                        last_chassis_ms = HAL_GetTick();
                        accepted = true;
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
                case ROBOT_VISION_MODE:
#if defined(ZDT42_VISION_TARGET) && !BLOCK_ONLY_TEST
                    manual_chassis = false;
                    Chassis_Stop();
                    LineFollow_Start();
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
                    accepted = true;
#endif
                    break;
                case ROBOT_BLOCK_EXIT:
#if defined(ZDT42_VISION_TARGET)
#if BLOCK_ONLY_TEST
                    /* 测试模式：不回巡线，重新武装一次低速接近 */
                    BlockVision_SetEnabled(false);
                    BlockVision_SetEnabled(true);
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

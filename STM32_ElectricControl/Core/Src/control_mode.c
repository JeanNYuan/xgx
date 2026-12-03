#include "control_mode.h"
#include "robot_can.h"
#include <math.h>
volatile ControlModeStatus control_mode;
volatile uint32_t middle_watch_debug;
#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "block_vision.h"
#include "mission.h"
#include "chassis.h"
#include "zdt42_can.h"
static uint32_t started_ms,last_run_ms,baseline,aligned_ms,heartbeat_ms,line_ms;
static void Owner(uint32_t mode){control_mode.mode=mode;control_mode.changed_ms=HAL_GetTick();++control_mode.revision;}
void ControlMode_Release(void)
{
    RobotCan_ReleaseManualChassis();
    bool block=BlockVision_IsEnabled();
    robot_can.vision_enabled=0U;LineFollow_Pause();BlockVision_SetEnabled(false);
    if(block)(void)Zdt42_Request(ZDT42_STOP,6U,0,0,0U);
    control_mode.stage=control_mode.wait_ms=0U;middle_watch_debug=0U;
    Owner(CONTROL_MANUAL);
}
void ControlMode_Init(void)
{
    control_mode.approach_speed=120.0f;control_mode.cruise_speed=360.0f;
    control_mode.reason=0U;ControlMode_Release();
}
void ControlMode_Claim(uint32_t owner){Owner(owner);control_mode.stage=control_mode.wait_ms=0U;control_mode.reason=0U;}
int32_t ControlMode_Select(uint32_t mode,float speed,float cruise)
{
    if(mode==3U){if(control_mode.mode!=CONTROL_AUTO)return -22;heartbeat_ms=HAL_GetTick();return 1;}
    if(mode>2U)return -1;
    if(mode==CONTROL_MANUAL){if(Mission_IsActive())Mission_Stop(0U);ControlMode_Release();control_mode.reason=0U;return 1;}
    if(robot_can.disable_latched)return -3;
    if(Mission_IsActive())return -30;
    if(!isfinite(speed)||speed<=0.0f||(mode==CONTROL_AUTO&&(!isfinite(cruise)||cruise<=0.0f)))return -1;
    if(mode==CONTROL_LINE&&!Chassis_IsReady())return -23;
    ControlMode_Release();control_mode.reason=0U;
    if(mode==CONTROL_LINE){LineFollow_SetSimulated(false);LineFollow_SetSession(0U);(void)LineFollow_SetSpeed(speed);LineFollow_Start();robot_can.vision_enabled=1U;Owner(CONTROL_LINE);return 1;}
    control_mode.approach_speed=speed;control_mode.cruise_speed=cruise;
    started_ms=heartbeat_ms=HAL_GetTick();last_run_ms=started_ms-500U;aligned_ms=0U;
    baseline=block_vision.frames;BlockVision_EnableMiddleWatch(1U);
    LineFollow_SetSimulated(false);LineFollow_SetSession(0U);
    Owner(CONTROL_AUTO);control_mode.stage=1U;control_mode.wait_ms=5000U;return 1;
}
void ControlMode_Update(void)
{
    uint32_t now=HAL_GetTick();
    if(robot_can.disable_latched){if(control_mode.mode!=CONTROL_MANUAL)ControlMode_Release();return;}
    if(control_mode.mode==CONTROL_GROUP&&!Mission_IsActive()){ControlMode_Claim(CONTROL_MANUAL);return;}
    if(control_mode.mode!=CONTROL_AUTO)return;
    if(Mission_IsActive()){ControlMode_Release();control_mode.reason=2U;return;}
    if(now-heartbeat_ms>=2000U){ControlMode_Release();control_mode.reason=1U;return;}
    if(control_mode.stage>=2U&&now-block_vision.last_frame_ms>=500U){ControlMode_Release();control_mode.reason=3U;return;}
    if((control_mode.stage==2U||control_mode.stage==5U)&&now-line_ms>=2000U&&now-line_follow.last_frame_ms>=2000U){ControlMode_Release();control_mode.reason=4U;return;}
    if(control_mode.stage==1U){
        Chassis_Stop();uint32_t elapsed=now-started_ms;control_mode.wait_ms=elapsed<5000U?5000U-elapsed:0U;
        if(elapsed>=5000U){
            if(now-last_run_ms>=500U){last_run_ms=now;LineFollow_SendRun();}
            /* Only new phase-1 frames from this entry can release the chassis. */
            if(block_vision.frames-baseline>=3U&&block_vision.vision_phase==1U&&now-block_vision.last_frame_ms<300U&&Chassis_IsReady()){
                (void)LineFollow_SetSpeed(control_mode.approach_speed);LineFollow_Start();robot_can.vision_enabled=1U;control_mode.stage=2U;line_ms=now;
            }
        }
    }else if(control_mode.stage==2U||control_mode.stage==3U){
        if(BlockVision_MiddleStage()==2U){LineFollow_Pause();robot_can.vision_enabled=0U;Chassis_Stop();aligned_ms=now;control_mode.stage=4U;}
        else if(control_mode.stage==2U&&BlockVision_MiddleStage()==1U){LineFollow_Pause();robot_can.vision_enabled=0U;control_mode.stage=3U;}
    }else if(control_mode.stage==4U){
        Chassis_Stop();uint32_t elapsed=now-aligned_ms;control_mode.wait_ms=elapsed<5000U?5000U-elapsed:0U;
        if(elapsed>=5000U){BlockVision_EnableRingWatch(1U,'R');(void)LineFollow_SetSpeed(control_mode.cruise_speed);LineFollow_Start();robot_can.vision_enabled=1U;control_mode.stage=5U;line_ms=now;}
    }else if(control_mode.stage==5U||control_mode.stage==6U){
        if(BlockVision_MiddleStage()==2U){LineFollow_Pause();robot_can.vision_enabled=0U;Chassis_Stop();control_mode.stage=7U;}
        else if(control_mode.stage==5U&&BlockVision_MiddleStage()==1U){LineFollow_Pause();robot_can.vision_enabled=0U;control_mode.stage=6U;}
    }else if(control_mode.stage==7U)Chassis_Stop();
    middle_watch_debug=(control_mode.stage>=2U?3U:0U)|((BlockVision_MiddleStage()&3U)<<3);
}
#else
void ControlMode_Init(void){control_mode.mode=0U;control_mode.revision=1U;}
void ControlMode_Release(void){control_mode.mode=0U;++control_mode.revision;}
void ControlMode_Claim(uint32_t owner){(void)owner;}
int32_t ControlMode_Select(uint32_t mode,float speed,float cruise){(void)speed;(void)cruise;if(mode)return -1;ControlMode_Release();return 1;}
void ControlMode_Update(void){}
#endif

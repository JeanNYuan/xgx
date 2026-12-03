#include <assert.h>
#include <stdio.h>
#include "control_mode.c"
volatile RobotCanCommand robot_can;
volatile BlockVisionStatus block_vision;
volatile LineFollowStatus line_follow;
static uint32_t tick,starts,runs,ring_starts,stops,axis_stops;static uint8_t block_stage;
static bool block_on,mission_active,chassis_ready=true;static float speed;
void RobotCan_ReleaseManualChassis(void){}
uint32_t HAL_GetTick(void){return tick;}
void Chassis_Stop(void){stops++;}
bool Chassis_IsReady(void){return chassis_ready;}
void LineFollow_Pause(void){robot_can.vision_enabled=0;}
void LineFollow_Start(void){starts++;}
void LineFollow_SendRun(void){runs++;}
void LineFollow_SetSimulated(bool b){(void)b;}
void LineFollow_SetSession(uint32_t s){(void)s;}
bool LineFollow_SetSpeed(float f){speed=f;return true;}
bool BlockVision_IsEnabled(void){return block_on;}
void BlockVision_SetEnabled(bool b){block_on=b;block_stage=0;}
void BlockVision_EnableMiddleWatch(uint32_t s){(void)s;block_on=true;block_stage=0;}
void BlockVision_EnableRingWatch(uint32_t s,uint8_t c){(void)s;assert(c=='R');ring_starts++;block_stage=0;}
uint8_t BlockVision_MiddleStage(void){return block_stage;}
bool Mission_IsActive(void){return mission_active;}
void Mission_Stop(uint32_t reason){(void)reason;mission_active=false;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t s,int32_t p,uint8_t acc){(void)s;(void)p;(void)acc;assert(a==ZDT42_STOP&&id==6);axis_stops++;return true;}
static void advance(uint32_t ms){while(ms){uint32_t step=ms>250?250:ms;tick+=step;ms-=step;if(control_mode.mode==CONTROL_AUTO)assert(ControlMode_Select(3,0,0)==1);block_vision.last_frame_ms=line_follow.last_frame_ms=tick;ControlMode_Update();}}
static void enter_auto(void){assert(ControlMode_Select(2,120,360)==1);block_vision.frames+=3;block_vision.vision_phase=1;advance(5000);assert(control_mode.stage==2&&robot_can.vision_enabled&&speed==120);}
int main(void){
 ControlMode_Init();advance(20000);assert(control_mode.mode==CONTROL_MANUAL&&starts==0&&!block_on&&!robot_can.vision_enabled);
 assert(ControlMode_Select(2,120,360)==1);advance(5000);assert(control_mode.stage==1&&starts==0&&runs);assert(ControlMode_Select(0,0,0)==1);advance(10000);assert(starts==0&&!block_on);
 enter_auto();assert(ControlMode_Select(0,0,0)==1);uint32_t n=starts;advance(10000);assert(starts==n&&control_mode.mode==0&&!robot_can.vision_enabled);
 enter_auto();block_stage=1;advance(20);assert(control_mode.stage==3&&!robot_can.vision_enabled);block_stage=2;advance(20);assert(control_mode.stage==4);advance(1000);assert(ControlMode_Select(0,0,0)==1);n=starts;advance(10000);assert(starts==n&&ring_starts==0);
 enter_auto();block_stage=2;advance(20);advance(5000);assert(control_mode.stage==5&&speed==360&&ring_starts==1);block_stage=1;advance(20);assert(control_mode.stage==6&&!robot_can.vision_enabled);block_stage=2;advance(20);assert(control_mode.stage==7);n=starts;advance(5000);assert(starts==n);
 assert(ControlMode_Select(0,0,0)==1);enter_auto();tick+=2001;ControlMode_Update();assert(control_mode.mode==0&&control_mode.reason==1&&!block_on&&!robot_can.vision_enabled);
 enter_auto();tick+=501;assert(ControlMode_Select(3,0,0)==1);ControlMode_Update();assert(control_mode.mode==0&&control_mode.reason==3);
 enter_auto();robot_can.disable_latched=1;ControlMode_Update();n=starts;advance(10000);assert(control_mode.mode==0&&starts==n&&ControlMode_Select(2,120,360)==-3);robot_can.disable_latched=0;
 ControlMode_Release();ControlMode_Claim(CONTROL_GROUP);mission_active=true;assert(ControlMode_Select(2,120,360)==-30);assert(ControlMode_Select(0,0,0)==1&&!mission_active&&control_mode.mode==0);ControlMode_Claim(CONTROL_GROUP);mission_active=false;ControlMode_Update();assert(control_mode.mode==0);
 chassis_ready=false;assert(ControlMode_Select(1,80,360)==-23);chassis_ready=true;assert(ControlMode_Select(1,80,360)==1&&speed==80&&control_mode.mode==1);n=starts;advance(15000);assert(starts==n&&ring_starts==1);assert(ControlMode_Select(0,0,0)==1);
 assert(axis_stops&&stops);puts("PASS: boot manual, fresh-frame gate, cancel waiting/approach/alignment/resume timers, complete auto route, heartbeat/vision/latch stop, group ownership and isolated line mode");
}

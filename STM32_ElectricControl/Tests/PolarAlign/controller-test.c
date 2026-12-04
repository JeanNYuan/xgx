
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "polar_align.h"
#include "robot_config.h"
#include "dm4310.h"
#include "zdt42_can.h"
#include "block_vision.h"
#include "control_mode.h"
#include "robot_can.h"
volatile Dm4310Status dm4310;
volatile Zdt42Status zdt42_status[6];
volatile Zdt42Result zdt42_results[6];
volatile BlockVisionStatus block_vision;
volatile ControlModeStatus control_mode;
volatile RobotCanCommand robot_can;
static uint32_t tick=1000,dm_moves,axis_moves,stops,session_id;
static uint8_t requested_color;
static unsigned line_runs;
void LineFollow_SetSimulated(bool b){assert(!b);}
void LineFollow_SetSession(uint32_t s){assert(s==0);}
void LineFollow_SendRun(void){line_runs++;}
uint32_t HAL_GetTick(void){return tick;}
void Chassis_Stop(void){stops++;}
bool Mission_IsActive(void){return false;}
void ControlMode_Release(void){PolarAlign_Stop();control_mode.mode=CONTROL_MANUAL;}
void ControlMode_Claim(uint32_t m){PolarAlign_Stop();control_mode.mode=m;}
void BlockVision_SetSession(uint32_t s){session_id=s;}
void BlockVision_BeginPhase(uint8_t phase,uint8_t color,bool actuate,bool simulated){
 assert(phase==2&&session_id>1000&&!actuate&&!simulated);requested_color=color;block_vision.phase=1;
}
bool Dm4310_SetPosition(float q,float v){assert(v==.3f);dm_moves++;dm4310.position_rad=q;dm4310.received++;return true;}
bool Dm4310_Hold(void){stops++;return true;}
bool Dm4310_Disable(void){stops++;return true;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t rpm,int32_t pulses,uint8_t acc){
 if(a==ZDT42_STOP){assert(id==5||id==6);stops++;return true;}
 assert(a==ZDT42_MOVE_ABSOLUTE&&id==6&&rpm==60&&acc==100);axis_moves++;
 zdt42_status[5].position_deg=pulses*360.0f/3200.0f;zdt42_status[5].received++;zdt42_results[5]=ZDT42_RESULT_ACK;return true;
}
static void fresh(void){dm4310.online=1;dm4310.updated_ms=tick;dm4310.received++;for(unsigned i=4;i<6;i++){zdt42_status[i].online=1;zdt42_status[i].updated_ms=tick;zdt42_status[i].motor_flags=1;zdt42_status[i].received++;}}
static void reset(void){PolarAlign_Stop();memset((void*)&robot_can,0,sizeof(robot_can));memset((void*)&block_vision,0,sizeof(block_vision));memset((void*)zdt42_status,0,sizeof(zdt42_status));memset((void*)zdt42_results,0,sizeof(zdt42_results));dm4310.safety_fault=0;dm4310.position_rad=-2.5f;dm4310.state=1;control_mode.mode=0;dm_moves=axis_moves=0;fresh();}
static int command(unsigned op,char color){uint8_t p[32]={36};p[1]=op;p[2]=color;return PolarAlign_Command(p);}
static void frame(char color,int dx,int dy,unsigned state,unsigned phase){tick+=220;fresh();block_vision.frames++;block_vision.color=color;block_vision.dx=dx;block_vision.dy=dy;block_vision.state=state;block_vision.phase=phase;block_vision.last_frame_ms=tick;PolarAlign_Update();}
int main(void){
 assert(ROBOT_AUTO_START==0); /* This target must never start the route at boot. */
 reset();assert(command(5,'R')==1&&requested_color=='R');frame('B',40,20,1,1);assert(!dm_moves&&!axis_moves);
 frame('R',40,20,1,1);assert(dm_moves==1&&axis_moves==1&&fabsf(polar_align.goal_rad+2.52f)<.0001f&&polar_align.goal_pulses==40);
 frame('R',35,18,1,1);assert(polar_align.state==4&&dm_moves==1&&axis_moves==1);
 frame('R',35,18,1,1);assert(dm_moves==1&&axis_moves==1);
 reset();assert(command(2,'G')==1);frame('G',-40,-20,1,1);assert(dm_moves==1&&polar_align.goal_pulses==-40&&fabsf(polar_align.goal_rad+2.48f)<.0001f);
 uint32_t before=stops;frame('?',0,0,8,1);assert(stops>before&&dm_moves==1&&axis_moves==1);
 tick+=2100;fresh();PolarAlign_Update();assert(polar_align.state==3&&polar_align.fault==8);
 reset();assert(command(2,'R')==1);zdt42_status[4].position_deg=2;frame('R',20,20,1,1);assert(polar_align.fault==2&&!dm_moves);
 reset();assert(command(2,'R')==1);tick+=1600;fresh();PolarAlign_Update();assert(polar_align.fault==3&&!dm_moves);
 reset();dm4310.position_rad=-12.495f;assert(command(2,'R')==1);frame('R',40,0,1,1);assert(polar_align.fault==6&&!dm_moves);
 reset();assert(command(2,'R')==1);frame('R',0,0,2,2);assert(polar_align.state==2&&!dm_moves);
 before=stops;assert(command(3,0)==1&&stops>before&&control_mode.mode==0);
 reset();control_mode.mode=CONTROL_AUTO;assert(command(2,'R')==-30);control_mode.mode=0;dm4310.safety_fault=1;assert(command(2,'R')==-4);
 reset();dm4310.online=0;zdt42_status[4].online=zdt42_status[5].online=0;
 assert(command(7,0)==1&&line_runs==1&&control_mode.mode==CONTROL_MANUAL&&!dm_moves&&!axis_moves);
 uint8_t observe[32]={36,6,'R',2};assert(PolarAlign_Command(observe)==1&&polar_align.state==5);
 assert(command(7,0)==1&&line_runs==2&&polar_align.state==5&&requested_color=='R');
 frame('R',50,-20,1,1);assert(polar_align.dx==50&&polar_align.dy==-20&&!dm_moves&&!axis_moves);
 for(unsigned i=0;i<100;i++){assert(command(4,0)==1);frame('R',30,10,1,1);}
 assert(polar_align.state==5&&!dm_moves&&!axis_moves);
 assert(command(3,0)==1&&control_mode.mode==0);
 puts("PASS: observation phase can start with offline motors, receives live pixel error, no movement beyond15s, heartbeat and stop supported");
 puts("PASS: manual-only image servo, existing PHASE color command, no chassis actuation, pixel signs/limits, single step exactly once, loss/heartbeat/height/stale/limit cancellation");
}

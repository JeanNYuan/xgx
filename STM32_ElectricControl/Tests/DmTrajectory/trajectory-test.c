#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm4310.c"
static uint32_t test_tick, test_free=3, pos_frames, test_aborts;
static float wire_position,wire_cap;
uint32_t HAL_GetTick(void){return test_tick;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return 42000000;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*p){(void)p;return test_free;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*p,CAN_TxHeaderTypeDef*h,uint8_t*d,uint32_t*m){
 (void)p;*m=1;if(h->StdId==257){memcpy(&wire_position,d,4);memcpy(&wire_cap,d+4,4);pos_frames++;}return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef*p){(void)p;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*p,CAN_FilterTypeDef*f){(void)p;(void)f;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*p){(void)p;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*p,uint32_t m){(void)p;(void)m;test_aborts++;return HAL_OK;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*p,uint32_t q){(void)p;(void)q;return 0;}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*p,uint32_t q,CAN_RxHeaderTypeDef*h,uint8_t*d){(void)p;(void)q;(void)h;(void)d;return HAL_ERROR;}
static void ready(void){dm4310.online=1;dm4310.state=1;dm4310.updated_ms=test_tick;dm4310.position_rad=dm4310.command_position_rad;dm4310.velocity_rad_s=dm4310.command_velocity_rad_s;}
static void step(uint32_t ms){test_tick+=ms;ready();Dm4310_Poll();}
static void run_end(void){for(unsigned i=0;i<20000&&dm4310.motion_state==1;i++)step(20);assert(dm4310.motion_state==2&&dm4310.remaining_s==0);}
static void profile_tests(void){
 DmTrajectory plan;float p,v;
 assert(DmTrajectory_Build(&plan,0,0,2,10,2));assert(fabsf(plan.total_s-2)<1e-5);assert(plan.count==2);
 DmTrajectory_Sample(&plan,.02f,&p,&v);assert(fabsf(p-.0004f)<1e-6&&fabsf(v-.04f)<1e-6);
 assert(DmTrajectory_Build(&plan,0,0,4,1,2));assert(fabsf(plan.total_s-4.5f)<1e-5&&plan.count==3);
 assert(!DmTrajectory_Build(&plan,12.49f,5,0,10,2));assert(!DmTrajectory_Build(&plan,0,0,2,10,0));
 assert(!DmTrajectory_Build(&plan,0,0,NAN,10,2));assert(!DmTrajectory_Build(&plan,0,0,13,10,2));
 for(unsigned n=1;n<=160;n++){
  float from=-6+(float)(n%41)*.25f,goal=-5+(float)(n%31)*.3f,a=.2f+(n%13)*.4f,limit=.3f+(n%9)*.5f;
  assert(DmTrajectory_Build(&plan,from,0,goal,limit,a));float prev_v=0,prev_p=from;
  for(float t=.005f;t<plan.total_s;t+=.005f){
   DmTrajectory_Sample(&plan,t,&p,&v);assert(isfinite(p)&&isfinite(v));
   assert(fabsf(v)<=limit+.0002f);assert(fabsf(v-prev_v)<=a*.005f+.0003f);
   assert(p>=fminf(from,goal)-.0002f&&p<=fmaxf(from,goal)+.0002f);
   assert(fabsf(p-prev_p)<=limit*.005f+.0002f);prev_p=p;prev_v=v;
  }
  DmTrajectory_Sample(&plan,plan.total_s+1,&p,&v);assert(p==goal&&v==0);
 }
 assert(DmTrajectory_Build(&plan,0,0,2,10,2));DmTrajectory_Sample(&plan,.4f,&p,&v);
 DmTrajectory next;assert(DmTrajectory_Build(&next,p,v,-1,.5f,2));float np,nv;DmTrajectory_Sample(&next,0,&np,&nv);assert(np==p&&nv==v);
 float pv=v;
 for(float t=.005f;t<next.total_s;t+=.005f){DmTrajectory_Sample(&next,t,&np,&nv);assert(fabsf(nv-pv)<=.0103f);pv=nv;}
}
int main(void){
 profile_tests();CAN_HandleTypeDef can={.Init={.TimeSeg1=10,.TimeSeg2=16}};assert(Dm4310_Init(&can)==HAL_OK);
 test_tick=100;ready();assert(dm4310.acceleration_rad_s2==2);assert(Dm4310_SetAcceleration(NAN)==-1&&Dm4310_SetAcceleration(0)==-1);
 assert(Dm4310_SetAcceleration(2)==1&&dm4310.motion_revision==2);
 assert(Dm4310_SetPosition(2,10));Dm4310_Poll();assert(pos_frames==1&&wire_position==0&&wire_cap>0);
 for(unsigned i=0;i<20;i++){float old=dm4310.command_velocity_rad_s;step(20);assert(fabsf(dm4310.command_velocity_rad_s-old)<=.0401f&&wire_cap<=10);}
 float elapsed=trajectory.elapsed_s;assert(Dm4310_SetPosition(2,10));assert(trajectory.elapsed_s==elapsed);assert(Dm4310_SetAcceleration(1)==-15);
 float pp=dm4310.command_position_rad,pv=dm4310.command_velocity_rad_s;
 assert(Dm4310_SetPosition(-1,1));assert(dm4310.command_position_rad==pp&&dm4310.command_velocity_rad_s==pv);
 for(unsigned i=0;i<2000&&dm4310.motion_state==1;i++){float old=dm4310.command_velocity_rad_s;step(20);assert(fabsf(dm4310.command_velocity_rad_s-old)<=.0402f);assert(fabsf(wire_position)<=12.5f);}
 assert(dm4310.motion_state==2&&wire_position==-1&&dm4310.command_velocity_rad_s==0);
 step(20);ready();assert(Dm4310_SetAcceleration(1)==1);assert(Dm4310_SetPosition(2,1));step(20);step(20);assert(dm4310.command_position_rad<0);
 /* Stop holds feedback immediately instead of planning back toward the old goal. */
 dm4310.position_rad=-.8f;assert(Dm4310_Hold());Dm4310_Poll();assert(wire_position==-.8f&&dm4310.motion_state==2);step(1000);assert(wire_position==-.8f);
 ready();assert(Dm4310_SetPosition(2,1));step(20);Dm4310_Disable();assert(!streaming&&dm4310.motion_state==4);
 disable_pending=false;ready();assert(Dm4310_SetPosition(2,1));step(20);test_tick+=501;uint32_t old_aborts=test_aborts;Dm4310_Poll();assert(!streaming&&dm4310.motion_state==3&&test_aborts>old_aborts);uint32_t frames=pos_frames;step(20);assert(pos_frames==frames);
 ready();assert(Dm4310_SetPosition(2,1));Dm4310_Poll();test_free=0;float saved=trajectory.elapsed_s;step(20);assert(trajectory.elapsed_s==saved);step(101);assert(!streaming&&dm4310.motion_state==5);test_free=3;frames=pos_frames;step(20);assert(pos_frames==frames);
 /* Explicit new target recovers; elapsed unsigned arithmetic works across tick wrap. */
 test_tick=UINT32_MAX-30;ready();assert(Dm4310_SetPosition(.3f,1));Dm4310_Poll();step(20);step(20);assert(dm4310.motion_state==1);run_end();assert(wire_position==.3f);
 ready();assert(Dm4310_SetPosition(2,1));step(20);Dm4310_LatchDisable();assert(!streaming&&!Dm4310_SetPosition(0,1)&&Dm4310_SetAcceleration(1)==-3);
 puts("PASS: triangular/trapezoidal profiles, 160 bounded paths, signed acceleration, continuous retarget/braking, duplicate targets, exact endpoints, wire samples, hold, stale/TX/timing/latch cancellation and tick wrap");
}

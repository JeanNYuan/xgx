#include <assert.h>
#include <stdio.h>
#include "block_vision.c"
void RobotPose_Send(UART_HandleTypeDef*u){(void)u;}
static uint32_t tick,moves;static uint8_t*rx;
volatile RobotCanCommand robot_can;
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_UART_GetError(const UART_HandleTypeDef*u){return u->ErrorCode;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*u,uint8_t*p,uint16_t n){assert(n==1);rx=p;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*u,const uint8_t*p,uint16_t n,uint32_t ms){(void)u;(void)p;(void)n;(void)ms;return HAL_OK;}
void Chassis_Stop(void){}
bool Chassis_SetVelocity(const ChassisVelocity*v){(void)v;moves++;return true;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t speed,int32_t pulses,uint8_t acceleration){(void)a;(void)id;(void)speed;(void)pulses;(void)acceleration;moves++;return true;}
static void line_input(UART_HandleTypeDef*u,const char*s){for(;*s;s++){*rx=(uint8_t)*s;u->RxState=HAL_UART_STATE_READY;BlockVision_RxCplt(u);}BlockVision_Update();}
int main(void){UART_HandleTypeDef u={HAL_UART_STATE_READY,0};BlockVision_Init(&u);BlockVision_BeginPhase(1,'?',false,true);
 assert(!BlockVision_Inject(2,'R',0,0,0,1,2));assert(BlockVision_Inject(1,'R',0,0,0,1,2));
 for(unsigned i=0;i<10000;i++)BlockVision_Update();assert(block_vision.phase!=2&&block_vision.grab_events==0);
 tick+=20;assert(BlockVision_Inject(1,'R',0,0,0,1,2));BlockVision_Update();assert(block_vision.phase!=2);
 tick+=20;assert(BlockVision_Inject(1,'R',0,0,0,1,2));BlockVision_Update();assert(block_vision.phase==2&&block_vision.grab_events==1&&!moves);
 tick+=501;BlockVision_Update();assert(block_vision.phase!=2);
 BlockVision_BeginPhase(4,'B',false,true);for(unsigned i=0;i<4;i++){tick+=20;assert(BlockVision_Inject(4,'R',0,0,0,1,2));BlockVision_Update();}assert(block_vision.phase!=2);
 for(unsigned i=0;i<4;i++){tick+=20;assert(BlockVision_Inject(4,'B',0,0,0,1,2));BlockVision_Update();}assert(block_vision.phase==2);
 BlockVision_SetSession(123);BlockVision_BeginPhase(5,'R',false,false);line_input(&u,"$P,123,5,R,0,0,0,1,2\r\n");assert(block_vision.color=='R'&&block_vision.vision_phase==5);
 uint32_t frames=block_vision.frames;line_input(&u,"$P,123,5,R,999999,0,0,1,2\n");line_input(&u,"$P,123,4,R,0,0,0,1,2\n");line_input(&u,"$OK,5,R\n");assert(block_vision.frames==frames);
 line_input(&u,"$P,122,5,R,0,0,0,1,2\n");assert(block_vision.frames==frames);
 BlockVision_BeginPhase(2,'?',false,true);const char colors[]="RGB";for(unsigned i=0;i<3;i++){tick+=20;assert(BlockVision_Inject(2,colors[i],0,0,0,1,2));BlockVision_Update();}assert(block_vision.phase!=2);
 puts("PASS: fresh-frame alignment, main-loop replay rejection, phase/color gates, 3/4-frame confirmation, stale reset, actual UART text parsing, malformed samples and standalone OK rejection");}

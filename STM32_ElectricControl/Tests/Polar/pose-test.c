#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm4310.c"
static uint32_t tick,count,last_id,zero_frames,aborts,free_slots=3;
static uint8_t last_data[8],rx_state;static bool response;static float rx_position,rx_velocity;
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return 42000000;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*p){(void)p;return free_slots;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*p,CAN_TxHeaderTypeDef*h,uint8_t*d,uint32_t*m){(void)p;*m=1;last_id=h->StdId;memcpy(last_data,d,8);count++;if(d[0]==255&&d[6]==255&&d[7]==254)zero_frames++;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef*p){assert(p->Init.Prescaler==3);return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*p,CAN_FilterTypeDef*f){(void)p;assert(f->FilterBank==14);return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*p){(void)p;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*p,uint32_t m){(void)p;(void)m;aborts++;return HAL_OK;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*p,uint32_t q){(void)p;(void)q;return response;}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*p,uint32_t q,CAN_RxHeaderTypeDef*h,uint8_t*d){
 (void)p;(void)q;*h=(CAN_RxHeaderTypeDef){.StdId=0x11,.IDE=0,.RTR=0,.DLC=8};
 uint32_t pos=(uint32_t)lroundf((rx_position+12.5f)*65535/25),vel=(uint32_t)lroundf((rx_velocity+30)*4095/60);
 memset(d,0,8);d[0]=(rx_state<<4)|1;d[1]=(uint8_t)(pos>>8);d[2]=(uint8_t)pos;d[3]=(uint8_t)(vel>>4);d[4]=(uint8_t)(vel<<4);response=false;return HAL_OK;
}
static void feed(uint8_t state,float pos,float vel){rx_state=state;rx_position=pos;rx_velocity=vel;response=true;Dm4310_Poll();}
static void exact(float position,float limit){float p,v;assert(last_id==257);memcpy(&p,last_data,4);memcpy(&v,last_data+4,4);assert(p==position&&v==limit);}

#include "robot_pose.h"
#include "zdt42_can.h"
volatile Zdt42Status zdt42_status[ZDT42_MOTOR_COUNT];
static char uart_text[128];
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*u,const uint8_t*d,uint16_t n,uint32_t timeout){(void)u;(void)timeout;assert(n<sizeof(uart_text));memcpy(uart_text,d,n);uart_text[n]=0;return HAL_OK;}
int main(void){
 CAN_HandleTypeDef can={.Init={.TimeSeg1=10,.TimeSeg2=16}};assert(Dm4310_Init(&can)==HAL_OK);tick=100;feed(1,-3.14f,0);
 assert(fabsf(Dm4310_WorldDegrees(-3.14f)-180)<.001f);assert(fabsf(Dm4310_WorldDegrees(-1.5f)-273.9656f)<.002f);assert(fabsf(Dm4310_WorldDegrees(-1)-302.613f)<.002f);
 float q;assert(!Dm4310_WorldToPosition(0,&q));assert(Dm4310_WorldToPosition(180,&q)&&fabsf(q+3.14f)<.00001f);assert(Dm4310_WorldToPosition(-86.0344f,&q)&&fabsf(q+1.5f)<.00001f);
 assert(!Dm4310_SetPosition(-.9f,10)&&!Dm4310_SetPosition(-5.1f,10)&&!Dm4310_SetPosition(0,10));assert(Dm4310_SetPosition(-5,10));Dm4310_Poll();exact(-5,10);assert(Dm4310_SetPosition(-1,10));Dm4310_Poll();exact(-1,10);
 for(int i=0;i<=400;i++){float raw=-5+(float)i*.01f;assert(Dm4310_WorldToPosition(Dm4310_WorldDegrees(raw),&q)&&fabsf(q-raw)<.00001f);}
 RobotPose pose;RobotPose_Get(&pose);assert(pose.flags==1);UART_HandleTypeDef uart={0};RobotPose_Send(&uart);assert(strncmp(uart_text,"$POSE,1,?,",10)==0);RobotPolarTargets t;assert(!RobotPose_ToTargets(100,180,50,&t));
 assert(RobotPose_ConfigureAxis(6,3200,8,100,0));assert(RobotPose_ConfigureAxis(5,3200,-10,50,360));assert(!RobotPose_ConfigureAxis(6,3200,0,100,0));
 zdt42_status[5].online=zdt42_status[4].online=1;zdt42_status[5].updated_ms=zdt42_status[4].updated_ms=tick;zdt42_status[5].position_deg=360;zdt42_status[4].position_deg=720;dm4310.position_rad=-3.14f;
 RobotPose_Get(&pose);assert(pose.flags==7&&fabsf(pose.radius_mm-108)<.001f&&fabsf(pose.height_mm-40)<.001f&&fabsf(pose.x_mm+108)<.001f&&fabsf(pose.y_mm)<.001f);
 uint32_t frames=count;assert(RobotPose_ToTargets(116,273.9656f,30,&t));assert(t.pulses6==6400&&t.pulses5==9600&&fabsf(t.dm_rad+1.5f)<.00001f&&count==frames);
 assert(!RobotPose_ToTargets(116,0,30,&t));assert(!RobotPose_ToTargets(-1,180,30,&t));
 /* Emergency hold remains possible outside the user target workspace. */
 dm4310.position_rad=0;assert(Dm4310_Hold());Dm4310_Poll();exact(0,.3f);assert(!Dm4310_SetPosition(0,.3f));
 assert(Dm4310_SetWorldConfig(-3.14f,180,-1)==-12);Dm4310_Disable();tick+=20;feed(0,0,0);assert(Dm4310_SetWorldConfig(-3.14f,180,-1)==1);assert(fabsf(Dm4310_WorldDegrees(-1.5f)-86.0344f)<.002f);
 assert(Dm4310_SetZero()==1&&!dm_world.valid&&!Dm4310_WorldToPosition(180,&q));tick+=100;feed(0,0,0);assert(Dm4310_SetWorldConfig(0,180,1)==1&&dm_world.valid);
 tick+=1300;RobotPose_Get(&pose);assert(pose.flags==0);
 puts("PASS: raw limits/endpoints, 401 motor/world round-trips, rear180/CCW examples, wrapping/unreachable angles, calibrated r6/z5/XY and pulse targets, uncalibrated/stale flags, read-only vision pose query, out-of-range hold and zero invalidation");
}

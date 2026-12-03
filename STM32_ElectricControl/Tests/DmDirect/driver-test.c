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
int main(void){
 CAN_HandleTypeDef can={.Init={.TimeSeg1=10,.TimeSeg2=16}};assert(Dm4310_Init(&can)==HAL_OK);tick=100;feed(1,1,0);
 assert(Dm4310_SetPosition(-2,10));Dm4310_Poll();exact(-2,10);tick+=20;feed(1,1,0);exact(-2,10);
 assert(Dm4310_SetPosition(-4,20));Dm4310_Poll();exact(-4,20);assert(aborts);
 assert(!Dm4310_SetPosition(NAN,10)&&!Dm4310_SetPosition(0,0)&&!Dm4310_SetPosition(13,10));
 tick+=20;feed(1,.4f,0);float actual=dm4310.position_rad;assert(Dm4310_Hold());Dm4310_Poll();exact(actual,.3f);
 Dm4310_Disable();assert(!streaming);tick+=20;feed(0,.4f,0);assert(!disable_pending&&!Dm4310_SetPosition(0,1));
 assert(Dm4310_SetZero()==1&&last_data[7]==254);tick+=100;feed(0,0,0);assert(dm4310.zero_state==2&&dm4310.zero_count==1&&!streaming);
 feed(1,0,0);assert(Dm4310_SetPosition(-1,5));Dm4310_Poll();exact(-1,5);tick+=501;Dm4310_Poll();assert(!streaming&&!dm4310.online);uint32_t before=count;tick+=20;feed(1,0,0);assert(count==before); /* no automatic replay */
 assert(Dm4310_SetPosition(-3,1));Dm4310_LatchDisable();assert(!streaming&&!Dm4310_Enable()&&!Dm4310_SetPosition(1,1));
 puts("PASS: first CAN frame is exact final position/velocity, repeated target unchanged, immediate retarget/hold, validation, disable/zero/stale/latch cancellation and no automatic replay");
}

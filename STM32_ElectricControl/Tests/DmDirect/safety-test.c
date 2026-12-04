#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm4310.c"
static uint32_t tick,count,last_id,zero_frames,disable_frames,position_frames,aborts,free_slots=3;
static uint8_t last_data[8],rx_state;static bool response;static float rx_position,rx_velocity;
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return 42000000;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*p){(void)p;return free_slots;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*p,CAN_TxHeaderTypeDef*h,uint8_t*d,uint32_t*m){(void)p;*m=1;last_id=h->StdId;memcpy(last_data,d,8);count++;if(h->StdId==257)position_frames++;if(d[0]==255&&d[6]==255&&d[7]==253)disable_frames++;if(d[0]==255&&d[6]==255&&d[7]==254)zero_frames++;return HAL_OK;}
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

static CAN_HandleTypeDef can={.Init={.TimeSeg1=10,.TimeSeg2=16}};
static void start(float q){assert(Dm4310_Init(&can)==HAL_OK);tick+=100;feed(1,q,0);}
static void walk(float goal,float speed){
 assert(Dm4310_SetPosition(goal,speed));
 for(unsigned i=0;i<1000;i++){
  Dm4310_Poll();float next=dm4310.position_rad;
  if(last_id==257)memcpy(&next,last_data,4);
  float q=dm4310.position_rad;
  assert(fabsf(next-goal)<0.00001f);
  float sent_speed;memcpy(&sent_speed,last_data+4,4);assert(sent_speed==speed);
  assert(goal>=q-0.001f?next>=q-0.001f:next<=q+0.001f);
  float step=speed*.02f,delta=next-q;
  q+=fminf(step,fmaxf(-step,delta));tick+=20;feed(1,q,0);
  assert(!dm4310.safety_fault);
  if(fabsf(dm4310.position_rad-goal)<.002f)return;
 }
 assert(!"route failed to converge");
}
int main(void){
 start(-1.63f);walk(-4.2f,5.0f);walk(-1.63f,5.0f);
 assert(!Dm4310_SetPosition(12.6f,1)&&!Dm4310_SetPosition(-12.6f,1));
 start(-2);walk(1,5);start(-5.5f);assert(Dm4310_Enable());walk(-7,.5f);
 start(-4.2f);assert(Dm4310_SetPosition(-1.63f,1));Dm4310_Poll();
 tick+=20;feed(1,-4.05f,0);tick+=20;feed(1,-4.20f,0);
 assert(dm4310.safety_fault==2&&!streaming&&disable_frames);
 uint32_t before=position_frames;assert(!Dm4310_Enable()&&!Dm4310_SetPosition(-2,1)&&!Dm4310_Hold());
 tick+=20;feed(0,-4.2f,0);assert(position_frames==before);
 start(-4.9f);assert(Dm4310_SetPosition(-5.5f,1));tick+=20;feed(1,-5.01f,0);
 assert(!dm4310.safety_fault&&streaming);
 start(-4.2f);assert(Dm4310_SetPosition(-1.63f,1));tick+=20;feed(1,2.08f,0);
 assert(dm4310.safety_fault==5&&!streaming);
 start(-2);assert(Dm4310_SetPosition(-3,1));tick+=151;Dm4310_Poll();
 assert(dm4310.safety_fault==4&&!streaming);
 before=position_frames;tick+=20;feed(1,-2,0);assert(position_frames==before);
 start(0);walk(-1.63f,.5f); /* Initial zero can enter the negative working interval. */
 float world_q;assert(Dm4310_WorldToPosition(180,&world_q)&&fabsf(world_q+3.14f)<.0001f);
 assert(Dm4310_WorldToPosition(0,&world_q)&&fabsf(world_q-(-3.14f-3.14159265f))<.0001f);
 puts("PASS: positive rad, crossing old -5 boundary, enable below -5, calibrated-turn world mapping, monotonic -1.63 -> -4.2 -> -1.63, direct final target and unchanged 5rad/s speed, wrong-direction/jump/stale latching, no auto replay, zero-start route");
}

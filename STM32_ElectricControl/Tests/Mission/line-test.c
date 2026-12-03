#include <assert.h>
#include <stdio.h>
#include "line_follow.c"
#include "pid.c"
static uint32_t tick=1000,rings,run_frames;static uint16_t ring_ids[8];static uint8_t*rx;
static ChassisVelocity last_velocity;static unsigned moves;
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_UART_GetError(const UART_HandleTypeDef*u){return u->ErrorCode;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*u,uint8_t*p,uint16_t n){assert(n==1);rx=p;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*u,const uint8_t*p,uint16_t n,uint32_t timeout){(void)u;(void)n;(void)timeout;if(!memcmp(p,"$RUN",4))run_frames++;return HAL_OK;}
void Chassis_Stop(void){}
bool Chassis_IsReady(void){return true;}
bool Chassis_SetVelocity(const ChassisVelocity*v){last_velocity=*v;moves++;return true;}
bool Zdt42_StopAllFast(void){return true;}
void Mission_OnRing(uint16_t id,uint8_t color){assert(color=='R'||color=='G'||color=='B');ring_ids[rings++]=id;}
static void input(UART_HandleTypeDef*u,const uint8_t*p,unsigned n){for(unsigned i=0;i<n;i++){*rx=p[i];u->RxState=HAL_UART_STATE_READY;LineFollow_RxCplt(u);}LineFollow_Update();}
int main(void){UART_HandleTypeDef uart={HAL_UART_STATE_READY,0};LineFollow_Init(&uart);LineFollow_Start();LineFollow_Update();assert(run_frames==1);
 uint8_t steer[]={0xAA,0x55,3,0x22,1,100,0,0,0};steer[8]=FrameCrc(steer+2,6);input(&uart,steer,sizeof(steer));assert(moves==1&&last_velocity.vx==360&&last_velocity.omega<0);
 const char ring_text[]="$RING,123,R\r\n";input(&uart,(const uint8_t*)ring_text,7);assert(!rings);input(&uart,(const uint8_t*)ring_text+7,sizeof(ring_text)-8);assert(rings==1&&ring_ids[0]==123);
 const char cross[]="$CROSS,1\n";input(&uart,(const uint8_t*)cross,sizeof(cross)-1);assert(rings==1);
 LineFollow_SetSession(7);const char current[]="$RING,7,124,B\n",old[]="$RING,6,125,B\n";input(&uart,(const uint8_t*)old,sizeof(old)-1);assert(rings==1);input(&uart,(const uint8_t*)current,sizeof(current)-1);assert(rings==2&&ring_ids[1]==124);
 LineFollow_Pause();LineFollow_SetSimulated(true);assert(LineFollow_SetSpeed(80));LineFollow_Start();tick+=20;LineFollow_Inject(0,0);LineFollow_Update();assert(last_velocity.vx==80&&last_velocity.omega==0&&run_frames==1);
 input(&uart,(const uint8_t*)ring_text,sizeof(ring_text)-1);assert(rings==2);
 tick+=2001;LineFollow_Update();assert(line_follow.state==LINE_FOLLOW_STALE);
 /* Current K230 keeps transmitting after STOP. Drain paused bytes without
    running the parser or issuing motion, then accept a fresh frame on resume. */
 LineFollow_Pause();LineFollow_SetSimulated(false);LineFollow_SetSession(0);
 unsigned stopped_moves=moves;uint32_t errors=line_follow.rx_errors;
 for(unsigned batch=0;batch<100;batch++){
  for(unsigned i=0;i<sizeof(steer);i++){*rx=steer[i];uart.RxState=HAL_UART_STATE_READY;LineFollow_RxCplt(&uart);}
  LineFollow_DiscardPausedInput();
 }
 assert(rx_head==rx_tail&&frame_size==0&&moves==stopped_moves&&line_follow.rx_errors==errors);
 LineFollow_Start();LineFollow_Update();input(&uart,steer,sizeof(steer));assert(moves==stopped_moves+1&&last_velocity.vx==80);
 puts("PASS: real 9-byte CRC line frames, forward+yaw vector PID, fragmented RING, legacy CROSS isolation, 80mm/s mission speed and simulated/real input isolation");}

#include "block_vision.h"
#include "chassis.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define FRAME_TIMEOUT_MS 500U
volatile BlockVisionStatus block_vision;
static UART_HandleTypeDef *vision_uart;
static uint8_t rx_byte;
static volatile uint8_t ring[256],head,tail;
static char line[96];static unsigned size;
static uint32_t errors_seen,processed,last_gantry_ms,last_phase_tx;
static uint32_t session_id;
static uint8_t expected_phase,target,aligned_count,aligned_color;
static bool enabled,actuate=true,simulated,grab_latched,axis_stopped,phase_seen,middle_approach;
static void Arm(void){if(vision_uart&&vision_uart->RxState==HAL_UART_STATE_READY)(void)HAL_UART_Receive_IT(vision_uart,&rx_byte,1);}
static bool Color(int c){return c=='R'||c=='G'||c=='B';}
static bool Sample(unsigned phase,int color,int dx,int dy,int deg,int aligned,int state)
{
 if(phase>6U||(!Color(color)&&color!='?')||dx<-2000||dx>2000||dy<-2000||dy>2000||deg<-18000||deg>18000||aligned<0||aligned>1||!(state==0||state==1||state==2||state==8||state==9))return false;
 if(expected_phase&&phase!=expected_phase)return false;
 block_vision.vision_phase=(uint8_t)phase;block_vision.color=(uint8_t)color;block_vision.dx=(int16_t)dx;block_vision.dy=(int16_t)dy;block_vision.deg_x100=(int16_t)deg;
 block_vision.aligned=(uint8_t)aligned;block_vision.state=(uint8_t)state;block_vision.last_frame_ms=HAL_GetTick();++block_vision.frames;phase_seen=true;return true;
}
static void ParseLine(void)
{
 int phase,dx,dy,deg,aligned,state,used=0;unsigned session;char color,order[8];bool ok=false;
 if(simulated)return;
 /* 上电第二块模式：K230 AUTO_RUN 会话号可能和 F407 默认不同，直接收，不校验 session。 */
 if((middle_approach||expected_phase)&&sscanf(line,"$P,%u,%d,%c,%d,%d,%d,%d,%d%n",&session,&phase,&color,&dx,&dy,&deg,&aligned,&state,&used)==8&&line[used]=='\0'&&(middle_approach||session==session_id))ok=Sample((unsigned)phase,color,dx,dy,deg,aligned,state);
 else if(!expected_phase&&sscanf(line,"$P,%d,%c,%d,%d,%d,%d,%d%n",&phase,&color,&dx,&dy,&deg,&aligned,&state,&used)==7&&line[used]=='\0')ok=Sample((unsigned)phase,color,dx,dy,deg,aligned,state);
 else if(!expected_phase&&sscanf(line,"$BLOCKS,%7[^,],%d,%d,%d,%d,%d%n",order,&dx,&dy,&deg,&aligned,&state,&used)==6&&line[used]=='\0'){
  ok=Sample(0,order[0],dx,dy,deg,aligned,state);if(ok){strncpy((char*)block_vision.order,order,3);block_vision.order[3]=0;}
 }else if(strncmp(line,"$OK,",4)==0)return;
 if(!ok)++block_vision.bad_frames;
}
void BlockVision_Init(UART_HandleTypeDef *uart){vision_uart=uart;enabled=false;head=tail=0;size=0;expected_phase=0;simulated=false;memset((void*)&block_vision,0,sizeof(block_vision));Arm();}
void BlockVision_RxCplt(UART_HandleTypeDef *uart)
{
 if(uart!=vision_uart)return;
 if(HAL_UART_GetError(uart)!=HAL_UART_ERROR_NONE){++block_vision.rx_errors;return;}
 uint8_t next=(uint8_t)(head+1U);if(next==tail)++block_vision.rx_errors;else{ring[head]=rx_byte;head=next;}Arm();
}
void BlockVision_UartError(UART_HandleTypeDef *uart){if(uart==vision_uart)++block_vision.rx_errors;}
static void Configure(bool on,uint8_t phase,uint8_t color,bool move,bool injected)
{
 enabled=on;expected_phase=phase;target=color;actuate=move;simulated=injected;grab_latched=false;axis_stopped=false;aligned_count=0;aligned_color=0;phase_seen=false;middle_approach=false;
 processed=block_vision.frames;size=0;tail=head;errors_seen=block_vision.rx_errors;block_vision.aligned=0;block_vision.phase=1;block_vision.vision_phase=phase;block_vision.color='?';last_phase_tx=HAL_GetTick()-500U;Chassis_Stop();
 if(!on&&vision_uart&&!injected)(void)HAL_UART_Transmit(vision_uart,(const uint8_t*)"$STOP\n",6,5);
}
void BlockVision_SetEnabled(bool on){Configure(on,0,'?',true,false);}
void BlockVision_BeginPhase(uint8_t phase,uint8_t color,bool move,bool injected){Configure(true,phase,color,move,injected);}
void BlockVision_SetSession(uint32_t session){session_id=session;}
void BlockVision_EnableMiddleWatch(uint32_t session)
{
    /* 上电第二块模式：只监听 K230 的第二块对准信号，不接管底盘速度。
       巡线由 main.c 保持 120mm/s；对准后这里负责停车。 */
    Configure(true, 1U, '?', false, false);
    session_id = session;
    middle_approach = true;
}
bool BlockVision_IsEnabled(void){return enabled;}
bool BlockVision_Inject(uint8_t phase,uint8_t color,int16_t dx,int16_t dy,int16_t deg,uint8_t aligned,uint8_t state){return enabled&&simulated&&Sample(phase,color,dx,dy,deg,aligned,state);}
void BlockVision_Update(void)
{
 Arm();if(errors_seen!=block_vision.rx_errors){errors_seen=block_vision.rx_errors;tail=head;size=0;aligned_count=0;grab_latched=false;}
 uint8_t end=head;while(tail!=end){uint8_t b=ring[tail];tail=(uint8_t)(tail+1U);if(b=='\n'||b=='\r'){if(size){line[size]=0;ParseLine();size=0;}}else if(size+1U<sizeof(line))line[size++]=(char)b;else{size=0;++block_vision.bad_frames;}}
 /* 中间块模式和巡线并行：vision_enabled 为 1 时也要继续解析物块串口。 */
 if(!enabled||(robot_can.vision_enabled&&!middle_approach))return;
 uint32_t now=HAL_GetTick();
 /* 第二块模式绝不能发 $PHASE，否则 K230 会退出 AUTO_RUN 轨迹跟踪。 */
 if(!middle_approach&&expected_phase&&!simulated&&!phase_seen&&now-last_phase_tx>=500U){char command[40];int n=snprintf(command,sizeof(command),"$PHASE,%lu,%u,%c\n",(unsigned long)session_id,expected_phase,target);(void)HAL_UART_Transmit(vision_uart,(const uint8_t*)command,(uint16_t)n,5);last_phase_tx=now;}
 if(!phase_seen||now-block_vision.last_frame_ms>=FRAME_TIMEOUT_MS){if(actuate)Chassis_Stop();aligned_count=0;grab_latched=false;block_vision.phase=1;return;}
 bool valid=(expected_phase?block_vision.state==1||block_vision.state==2:block_vision.state==0)&&Color(block_vision.color)&&(target=='?'||block_vision.color==target);
 bool centered=valid&&block_vision.aligned&&abs(block_vision.dx)<=6&&abs(block_vision.dy)<=8&&abs(block_vision.deg_x100)<=(expected_phase>=4?200:300);
 if(processed!=block_vision.frames){
  processed=block_vision.frames;
  if(aligned_color!=block_vision.color){aligned_count=0;grab_latched=false;axis_stopped=false;block_vision.phase=1;aligned_color=block_vision.color;}
  if(centered){if(aligned_count<255)++aligned_count;}
  else{aligned_count=0;grab_latched=false;axis_stopped=false;block_vision.phase=1;}
  if(aligned_count>=(expected_phase>=4?4U:3U)&&!grab_latched){grab_latched=true;++block_vision.grab_events;block_vision.phase=2;}
 }
 /* 第二块对准：直接停车。K230 已经做了 3 帧对准确认，这里不再等 F407 计数，
    避免多等几百毫秒导致车已经走过头；中间模式本来也不跑巡线/横向/龙门架闭环。 */
 if(middle_approach&&(grab_latched||(phase_seen&&block_vision.state==2U&&Color(block_vision.color)))){
  robot_can.vision_enabled=0U;
  Chassis_Stop();
  block_vision.phase=2U;
  middle_approach=false;
  enabled=false;
  return;
 }
 if(!valid||grab_latched){if(actuate){Chassis_Stop();if(!axis_stopped)axis_stopped=Zdt42_Request(ZDT42_STOP,6,0,0,0);}return;}
 if(!actuate)return;
 float vx=abs(block_vision.dx)>6?-(float)block_vision.dx*0.8f:0;if(vx>80)vx=80;if(vx< -80)vx= -80;
 const ChassisVelocity velocity={vx,0,0};(void)Chassis_SetVelocity(&velocity);
 if(abs(block_vision.dy)>8&&now-last_gantry_ms>=200U){int32_t pulses=(int32_t)block_vision.dy*2;if(pulses>400)pulses=400;if(pulses< -400)pulses= -400;if(Zdt42_Request(ZDT42_MOVE_INCREMENT,6,60,pulses,100))last_gantry_ms=now;}
}

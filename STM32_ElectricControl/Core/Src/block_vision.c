#include "block_vision.h"
#include "chassis.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include "robot_pose.h"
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
static uint32_t align_lost_ms;   /* when the align target disappeared */
static uint32_t align_recover_ms;/* when it reappeared after reversing */
static bool align_was_lost;
static uint32_t session_id;
static uint8_t expected_phase,target,aligned_count,aligned_color;
static bool enabled,actuate=true,simulated,grab_latched,axis_stopped,phase_seen,middle_approach,middle_align,middle_done;
/* ring_watch: 圆环模式。需要主动发 $PHASE,<session>,4,<color> 让 K230 进入找环模式；
   之后复用 middle_approach 的"进中心带停车 -> 切闭环对准"逻辑。 */
static bool ring_watch;
static void Arm(void){if(vision_uart&&vision_uart->RxState==HAL_UART_STATE_READY)(void)HAL_UART_Receive_IT(vision_uart,&rx_byte,1);}
static bool Color(int c){return c=='R'||c=='G'||c=='B';}
static bool Sample(unsigned phase,int color,int dx,int dy,int deg,int aligned,int state)
{
 if(phase>6U||(!Color(color)&&color!='?')||dx<-2000||dx>2000||dy<-2000||dy>2000||deg<-18000||deg>18000||aligned<0||aligned>1||!(state==0||state==1||state==2||state==8||state==9))return false;
 /* ring_watch: accept phase=1 red block as a red ring too (compat when K230
    has not switched to ring mode yet, or reports pickup phase by habit). */
 if(expected_phase&&phase!=expected_phase){
  if(!(ring_watch&&expected_phase==4U&&phase==1U&&Color(color)&&color=='R'))return false;
 }
 block_vision.vision_phase=(uint8_t)phase;block_vision.color=(uint8_t)color;block_vision.dx=(int16_t)dx;block_vision.dy=(int16_t)dy;block_vision.deg_x100=(int16_t)deg;
 block_vision.aligned=(uint8_t)aligned;block_vision.state=(uint8_t)state;block_vision.last_frame_ms=HAL_GetTick();++block_vision.frames;phase_seen=true;return true;
}
static void ParseLine(void)
{
 int phase,dx,dy,deg,aligned,state,used=0;unsigned session;char color,order[8];bool ok=false;
 if(simulated)return;
 if(strcmp(line,"$POSE?")==0){RobotPose_Send(vision_uart);return;}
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
 enabled=on;expected_phase=phase;target=color;actuate=move;simulated=injected;grab_latched=false;axis_stopped=false;aligned_count=0;aligned_color=0;phase_seen=false;middle_approach=false;middle_align=false;middle_done=false;ring_watch=false;
 align_lost_ms=0;align_recover_ms=0;align_was_lost=false;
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
/* 圆环模式：抓完物块后切到这里(pahse=4,target=R)，K230 改用 find_rings 找红环。
   进中心带(state=2)后复用 MiddleStage + 停车 + 闭环对准，逻辑与物块完全一致。 */
void BlockVision_EnableRingWatch(uint32_t session, uint8_t color)
{
    Configure(true, 4U, color ? color : 'R', false, false);
    session_id = session;
    middle_approach = true;
    ring_watch = true;
}
bool BlockVision_IsEnabled(void){return enabled;}
uint8_t BlockVision_MiddleStage(void){return middle_done?2U:(middle_align?1U:0U);}
bool BlockVision_Inject(uint8_t phase,uint8_t color,int16_t dx,int16_t dy,int16_t deg,uint8_t aligned,uint8_t state){return enabled&&simulated&&Sample(phase,color,dx,dy,deg,aligned,state);}
void BlockVision_Update(void)
{
 Arm();if(errors_seen!=block_vision.rx_errors){errors_seen=block_vision.rx_errors;tail=head;size=0;aligned_count=0;grab_latched=false;}
 uint8_t end=head;while(tail!=end){uint8_t b=ring[tail];tail=(uint8_t)(tail+1U);if(b=='\n'||b=='\r'){if(size){line[size]=0;ParseLine();size=0;}}else if(size+1U<sizeof(line))line[size++]=(char)b;else{size=0;++block_vision.bad_frames;}}
 /* 中间块模式和巡线并行：vision_enabled 为 1 时也要继续解析物块串口。 */
 if(!enabled||(robot_can.vision_enabled&&!middle_approach))return;
 /* 中间块已对准停稳：冻结底盘与龙门架，等 main.c 停满 5 秒后恢复巡线。
    不冻结的话，物块漂移会把 centered/grab_latched 清零、闭环又把车带动。 */
 if(middle_done){Chassis_Stop();if(!axis_stopped)axis_stopped=Zdt42_Request(ZDT42_STOP,6,0,0,0);return;}
 uint32_t now=HAL_GetTick();
 /* 第二块模式绝不能发 $PHASE，否则 K230 会退出 AUTO_RUN 轨迹跟踪。
    但圆环模式(ring_watch)必须发 $PHASE,4,<色> 才能切到 find_rings。 */
 if((!middle_approach||ring_watch)&&expected_phase&&!simulated&&!phase_seen&&now-last_phase_tx>=500U){char command[40];int n=snprintf(command,sizeof(command),"$PHASE,%lu,%u,%c\n",(unsigned long)session_id,expected_phase,target);(void)HAL_UART_Transmit(vision_uart,(const uint8_t*)command,(uint16_t)n,5);last_phase_tx=now;}
 if(!phase_seen||now-block_vision.last_frame_ms>=FRAME_TIMEOUT_MS){if(actuate)Chassis_Stop();aligned_count=0;grab_latched=false;block_vision.phase=1;return;}
 bool valid=(expected_phase?block_vision.state==1||block_vision.state==2:block_vision.state==0)&&Color(block_vision.color)&&(target=='?'||block_vision.color==target);
 /* Two distinct gates:
    - K230 state=2 = block entered the center band -> triggers STOP + enters
      the align closed loop (see middle_approach block below).
    - centered = the closed loop has actually driven the block to the grab
      center (|dx|<=6,|dy|<=8). Only THIS sets middle_done.
    Using state=2 for centered made middle_done latch on the very first frame
    after entering the loop, skipping the align loop entirely (car just sat
    for 5s and left without aligning). */
 bool centered=valid&&block_vision.aligned&&abs(block_vision.dx)<=6&&abs(block_vision.dy)<=8&&abs(block_vision.deg_x100)<=(expected_phase>=4?200:300);
 if(processed!=block_vision.frames){
  processed=block_vision.frames;
  if(aligned_color!=block_vision.color){aligned_count=0;grab_latched=false;axis_stopped=false;block_vision.phase=1;aligned_color=block_vision.color;}
  if(centered){if(aligned_count<255)++aligned_count;}
  else{aligned_count=0;grab_latched=false;axis_stopped=false;block_vision.phase=1;}
  if(aligned_count>=(expected_phase>=4?4U:3U)&&!grab_latched){grab_latched=true;++block_vision.grab_events;block_vision.phase=2;if(middle_align)middle_done=true;}
 }
 /* 第二块进入中心带(state=2)：先停车，然后切到“自动对准”阶段，
    复用任务系统原有的 dx->底盘前后、dy->6号龙门架闭环把物块精确到抓取位。
    K230 已做中心带确认，这里停车不等 F407 计数，避免走过头。 */
 /* ring_watch: stop as soon as K230 reports the red ring (state=2). K230
    already applies the 2s grace period so the pickup block is not mistaken
    for the ring; do not gate on dx/dy here, the ring flashes by at 360mm/s. */
 if(middle_approach&&(phase_seen&&block_vision.state==2U&&Color(block_vision.color))){
  robot_can.vision_enabled=0U;
  Chassis_Stop();
  block_vision.phase=1U;        /* 1=对位中：停车后开始自动对准 */
  middle_approach=false;
  middle_align=true;
  actuate=true;                 /* 打开底部的横向/龙门架对准闭环 */
  /* 对准相关状态归零，从当前帧重新开始计数 */
  aligned_count=0;aligned_color=0;grab_latched=false;axis_stopped=false;
  processed=block_vision.frames;   /* 本帧只用于停车，下一帧起进入闭环 */
  return;
 }
 if(!valid||grab_latched){
  if(!actuate)return;
  if(middle_align&&!grab_latched&&valid==false){
   /* Align target left the frame (block slid past at 120mm/s): reverse slowly
      until it comes back into view, then the dx/dy loop takes over. */
   if(align_lost_ms==0U)align_lost_ms=now;
   align_was_lost=true;
   if(now-align_lost_ms>=150U){const ChassisVelocity back={-40.0f,0.0f,0.0f};(void)Chassis_SetVelocity(&back);}
  }else{Chassis_Stop();if(!axis_stopped)axis_stopped=Zdt42_Request(ZDT42_STOP,6,0,0,0);}
  return;
 }
 /* Target just came back after reversing: hold still briefly so the vision
    lock stabilizes, then resume the fine align loop. Otherwise the loop's
    vx would immediately drive forward again and the block leaves the frame. */
 if(align_was_lost){
  /* Target just reappeared after reversing: hold still briefly, then resume
     the fine loop. Use a fresh recover timestamp (align_lost_ms spans the
     whole reverse period and cannot measure the hold). */
  if(align_recover_ms==0U)align_recover_ms=now;
  Chassis_Stop();
  if(now-align_recover_ms>=450U){align_was_lost=false;align_lost_ms=0;align_recover_ms=0;}
  else return;
 }
 if(!actuate)return;
 float vx=abs(block_vision.dx)>6?-(float)block_vision.dx*0.8f:0;if(vx>80)vx=80;if(vx< -80)vx= -80;
 const ChassisVelocity velocity={vx,0,0};(void)Chassis_SetVelocity(&velocity);
 if(abs(block_vision.dy)>8&&now-last_gantry_ms>=200U){int32_t pulses=(int32_t)block_vision.dy*2;if(pulses>400)pulses=400;if(pulses< -400)pulses= -400;if(Zdt42_Request(ZDT42_MOVE_INCREMENT,6,60,pulses,100))last_gantry_ms=now;}
}

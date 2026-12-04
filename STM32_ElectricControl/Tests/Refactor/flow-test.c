#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "control_mode.h"
#include "robot_config.h"
#include "block_vision.h"
#include "line_follow.h"
#include "robot_can.h"
#include "chassis.h"
#include "zdt42_can.h"
#include "pickup_cycle.h"

volatile PickupCycleStatus pickup_cycle;
bool PickupCycle_StartBootPose(void){pickup_cycle.state=PICKUP_DONE;return true;}
bool PickupCycle_StartStore(void){pickup_cycle.state=PICKUP_STORE;return true;}
bool PickupCycle_StartPlace(void){pickup_cycle.state=PICKUP_PLACE;return true;}
void PickupCycle_Update(void){}
void PickupCycle_Cancel(void){pickup_cycle.state=PICKUP_IDLE;}

volatile RobotCanCommand robot_can;
static UART_HandleTypeDef block_uart,line_uart;
static uint8_t *block_rx,*line_rx;
static uint32_t tick,motion_commands,axis_moves,phase_requests,run_requests;
static ChassisVelocity velocity;
static bool chassis_ready=true,mission_active;
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_UART_GetError(const UART_HandleTypeDef*u){return u->ErrorCode;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*u,uint8_t*p,uint16_t n)
{assert(n==1);if(u==&block_uart)block_rx=p;else line_rx=p;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*u,const uint8_t*p,uint16_t n,uint32_t timeout)
{
    (void)timeout;
    if(u==&block_uart&&n>=6&&memcmp(p,"$PHASE",6)==0)phase_requests++;
    if(u==&line_uart&&n>=4&&memcmp(p,"$RUN",4)==0)run_requests++;
    return HAL_OK;
}
bool Chassis_IsReady(void){return chassis_ready;}
void Chassis_Stop(void){velocity=(ChassisVelocity){0};}
bool Chassis_SetVelocity(const ChassisVelocity*v){velocity=*v;motion_commands++;return true;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t rpm,int32_t pulses,uint8_t acc)
{(void)rpm;(void)pulses;(void)acc;assert(id==6);if(a==ZDT42_MOVE_INCREMENT)axis_moves++;return true;}
bool Zdt42_StopAllFast(void){Chassis_Stop();return true;}
void RobotCan_ReleaseManualChassis(void){}
void RobotPose_Send(UART_HandleTypeDef*u){(void)u;}
bool Mission_IsActive(void){return mission_active;}
void Mission_Stop(uint32_t reason){(void)reason;mission_active=false;}
void Mission_OnRing(uint16_t id,uint8_t color){(void)id;(void)color;}

static void poll(void){BlockVision_Update();ControlMode_Update();LineFollow_Update();}
static void feed_block(unsigned phase,char color,int dx,int dy,unsigned aligned,unsigned state)
{
    char text[96];snprintf(text,sizeof(text),"$P,1,%u,%c,%d,%d,0,%u,%u\n",phase,color,dx,dy,aligned,state);
    for(const char*p=text;*p;p++){*block_rx=(uint8_t)*p;block_uart.RxState=HAL_UART_STATE_READY;BlockVision_RxCplt(&block_uart);}
    poll();
}
static uint8_t crc(const uint8_t*p,unsigned n)
{uint8_t c=0;for(unsigned i=0;i<n;i++){c^=p[i];for(unsigned j=0;j<8;j++)c=(uint8_t)((c<<1)^((c&128)?7:0));}return c;}
static void feed_line(void)
{
    uint8_t frame[9]={0xaa,0x55,3,0x22,0,0,0,0,0};frame[8]=crc(frame+2,6);
    for(unsigned i=0;i<9;i++){*line_rx=frame[i];line_uart.RxState=HAL_UART_STATE_READY;LineFollow_RxCplt(&line_uart);}
    poll();
}
static void step(unsigned ms){tick+=ms;poll();}
static void initialize(void)
{
    tick=motion_commands=axis_moves=phase_requests=run_requests=0;
    memset((void*)&robot_can,0,sizeof(robot_can));
    memset((void*)&line_follow,0,sizeof(line_follow));
    block_uart.RxState=line_uart.RxState=HAL_UART_STATE_READY;
    BlockVision_Init(&block_uart);LineFollow_Init(&line_uart);ControlMode_Init();
}
static void approach(void)
{
    ControlMode_StartBootAuto();
    feed_block(1,'?',0,0,0,8);step(20);feed_block(1,'?',0,0,0,8);step(20);feed_block(1,'?',0,0,0,8);
    assert(!motion_commands&&control_mode.stage==AUTO_WAIT_VISION);
    step(4960);assert(control_mode.stage==AUTO_WAIT_VISION); /* old frames do not release */
    feed_block(1,'?',0,0,0,8);
    assert(control_mode.stage==AUTO_APPROACH_BLOCK&&velocity.vx==120&&velocity.omega==0);
    assert(!robot_can.vision_enabled); /* no line steering on this leg */
}
static void align_block(void)
{
    step(20);feed_block(1,'B',20,12,0,2);
    assert(control_mode.stage==AUTO_ALIGN_BLOCK&&velocity.vx==0);
    step(20);feed_block(1,'B',15,12,0,1);
    assert(velocity.vx<0&&axis_moves>0);
    for(unsigned i=0;i<ALIGN_BLOCK_FRAMES;i++){step(20);feed_block(1,'B',0,0,1,2);}
    assert(control_mode.stage==AUTO_HOLD_BLOCK&&velocity.vx==0);
}
static void wait_then_follow(void)
{
    /* Five seconds alone must never release the car while storage is active. */
    for(unsigned i=0;i<300;i++){step(20);feed_block(1,'?',0,0,0,8);}
    assert(control_mode.stage==AUTO_HOLD_BLOCK);
    pickup_cycle.state=PICKUP_DONE;
    step(20);assert(control_mode.stage==AUTO_FOLLOW_RING&&robot_can.vision_enabled);
    /* Old phase1 red frames cannot suppress the phase4 command handshake. */
    uint32_t frames=block_vision.frames;
    feed_block(1,'R',0,0,1,2);assert(block_vision.frames==frames);
    assert(phase_requests>0);
    feed_line();assert(velocity.vx==360);
}
int main(void)
{
    initialize();approach();align_block();wait_then_follow();
    step(20);feed_block(4,'R',60,20,0,1); /* visible outside old center band */
    assert(control_mode.stage==AUTO_ALIGN_RING&&!robot_can.vision_enabled&&velocity.vx==0);
    step(20);feed_block(4,'R',30,12,0,1);assert(velocity.vx<0);
    for(unsigned i=0;i<ALIGN_RING_FRAMES;i++){step(20);feed_block(4,'R',0,0,1,2);}
    assert(control_mode.stage==AUTO_PLACE_BLOCK&&velocity.vx==0);
    for(unsigned i=0;i<300;i++)step(20);
    assert(control_mode.stage==AUTO_PLACE_BLOCK&&!robot_can.vision_enabled);
    pickup_cycle.state=PICKUP_DONE;step(20);
    assert(control_mode.stage==AUTO_FINISHED);
    for(unsigned i=0;i<300;i++){step(20);feed_block(4,'R',0,0,1,2);}
    assert(control_mode.stage==AUTO_FINISHED&&!robot_can.vision_enabled);

    initialize();ControlMode_StartBootAuto();
    /* A target before warmup can request alignment but cannot move the axis. */
    for(unsigned i=0;i<8;i++){step(20);feed_block(1,'B',20,12,0,2);}
    assert(!motion_commands&&!axis_moves&&control_mode.stage==AUTO_WAIT_VISION);
    assert(ControlMode_Select(CONTROL_MANUAL,0,0)==1);
    for(unsigned i=0;i<300;i++){step(20);feed_block(1,'B',20,12,0,2);}
    assert(control_mode.mode==CONTROL_MANUAL&&!motion_commands&&!axis_moves);

    initialize();approach();align_block();
    assert(ControlMode_Select(CONTROL_MANUAL,0,0)==1);uint32_t commands=motion_commands;
    for(unsigned i=0;i<300;i++){step(20);feed_block(1,'B',0,0,1,2);}
    assert(control_mode.mode==CONTROL_MANUAL&&motion_commands==commands&&!robot_can.vision_enabled);

    initialize();approach();step(ROBOT_VISION_TIMEOUT_MS);
    assert(control_mode.mode==CONTROL_MANUAL&&control_mode.reason==3&&velocity.vx==0);
    initialize();assert(ControlMode_Select(CONTROL_AUTO,120,360)==1);step(ROBOT_HOST_TIMEOUT_MS+1U);
    assert(control_mode.mode==CONTROL_MANUAL&&control_mode.reason==1);
    initialize();approach();robot_can.disable_latched=1;poll();commands=motion_commands;
    step(10000);assert(control_mode.mode==CONTROL_MANUAL&&motion_commands==commands&&velocity.vx==0);
    /* Explicit original route skips ALL boot/grasp/placement mechanism calls. */
    initialize();assert(ControlMode_Select(4,999,999)==1);
    assert(control_mode.original_route&&pickup_cycle.state==PICKUP_IDLE);
    feed_block(1,'?',0,0,0,8);step(20);feed_block(1,'?',0,0,0,8);step(20);feed_block(1,'?',0,0,0,8);
    for(unsigned i=0;i<248;i++){assert(ControlMode_Select(3,0,0)==1);step(20);feed_block(1,'?',0,0,0,8);}
    assert(control_mode.stage==AUTO_APPROACH_BLOCK&&velocity.vx==120);
    align_block();assert(pickup_cycle.state==PICKUP_IDLE);
    for(unsigned i=0;i<249;i++){ControlMode_Select(3,0,0);step(20);feed_block(1,'?',0,0,0,8);}
    assert(control_mode.stage==AUTO_HOLD_BLOCK);
    ControlMode_Select(3,0,0);step(20);assert(control_mode.stage==AUTO_FOLLOW_RING);
    feed_line();assert(velocity.vx==360);
    feed_block(4,'R',60,20,0,1);assert(control_mode.stage==AUTO_ALIGN_RING&&!robot_can.vision_enabled);
    for(unsigned i=0;i<ALIGN_RING_FRAMES;i++){step(20);feed_block(4,'R',0,0,1,2);}
    assert(control_mode.stage==AUTO_FINISHED&&pickup_cycle.state==PICKUP_IDLE&&velocity.vx==0);
    ControlMode_Select(0,0,0);assert(!control_mode.original_route);
    /* Byte fragments remain observable while paused, without moving the chassis. */
    uint32_t before_frames=line_follow.received_frames, before_moves=motion_commands;
    uint8_t raw[9]={0xaa,0x55,3,0x22,42,20,0,0,0};raw[8]=crc(raw+2,6);
    for(unsigned i=0;i<9;i++){*line_rx=raw[i];line_uart.RxState=HAL_UART_STATE_READY;LineFollow_RxCplt(&line_uart);poll();}
    assert(line_follow.received_frames==before_frames+1&&line_follow.error_px==20&&line_follow.seq==42&&line_follow.last_frame_ms==tick&&motion_commands==before_moves);
    puts("PASS: original route mode4, exact five-second holds, 120/360 speeds, ring stop, no mechanism calls, passive line diagnostics without motion");
    puts("PASS: flow waits for storage completion before line following; ring alignment starts placement, completion holds stop; cancellation/timeouts retained");
}

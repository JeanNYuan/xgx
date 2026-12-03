#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pickup_cycle.h"
#include "robot_config.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include "dm4310.h"
#include "hiwonder_servo.h"
#include "sg90_gripper.h"

volatile RobotCanCommand robot_can;
volatile Zdt42Status zdt42_status[6];
volatile Zdt42Result zdt42_results[6];
volatile Dm4310Status dm4310;
volatile HiwonderServoStatus hiwonder_servo[2];
volatile GripperStatus gripper;
static uint32_t tick, commands, stops, pulses[8], pulse_count;
static bool simulate_motion=true;
uint32_t HAL_GetTick(void){return tick;}
bool Gripper_IsReady(void){return !gripper.fault;}
void Gripper_Hold(void){gripper.moving=0;}
int32_t Gripper_Command(uint32_t op,uint32_t pulse,uint32_t duration)
{
    assert(op==1&&duration==20);assert(pulse==1600||pulse==2500);
    pulses[pulse_count++]=pulse;commands++;
    gripper.enabled=1;gripper.pulse_us=pulse;gripper.completed++;
    return 1;
}
bool Zdt42_Request(Zdt42Action action,uint8_t id,int32_t speed,int32_t target,uint8_t acceleration)
{
    assert(id==5||id==6);
    if(action==ZDT42_STOP){stops++;return true;}
    if(action==ZDT42_ENABLE){zdt42_status[id-1].motor_flags=1;return true;}
    assert(action==ZDT42_MOVE_ABSOLUTE&&acceleration==250&&speed>0);commands++;
    if(simulate_motion)zdt42_status[id-1].position_deg=target*360.0f/3200.0f;
    zdt42_results[id-1]=ZDT42_RESULT_ACK;
    return true;
}
bool Dm4310_Enable(void){dm4310.state=1;return true;}
bool Dm4310_SetPosition(float q,float speed)
{assert(q>=-5&&q<=-1&&(speed==5||speed==2));commands++;dm4310.position_rad=q;return true;}
bool Dm4310_Hold(void){stops++;return true;}
bool Dm4310_Disable(void){stops++;return true;}
int32_t HiwonderServo_Request(HiwonderAction a,uint32_t id,uint32_t position,uint32_t duration)
{
    (void)duration;assert(id==7);
    if(a==HIWONDER_STOP){stops++;return 1;}
    if(a==HIWONDER_ENABLE){hiwonder_servo[0].loaded=1;return 1;}
    if(a==HIWONDER_POSITION_MODE){hiwonder_servo[0].mode=0;return 1;}
    assert(a==HIWONDER_MOVE);commands++;hiwonder_servo[0].position=position;return 1;
}
static void fresh(void)
{
    for(unsigned i=4;i<6;i++){zdt42_status[i].online=1;zdt42_status[i].updated_ms=tick;zdt42_status[i].received++;}
    dm4310.online=1;dm4310.updated_ms=tick;dm4310.received++;
    hiwonder_servo[0].online=1;hiwonder_servo[0].valid=31;hiwonder_servo[0].received++;
    for(unsigned i=0;i<5;i++)hiwonder_servo[0].updated_ms[i]=tick;
}
static void poll(unsigned ms){tick+=ms;fresh();PickupCycle_Update();}
static void reset(void)
{
    memset((void*)&pickup_cycle,0,sizeof(pickup_cycle));
    memset((void*)zdt42_status,0,sizeof(zdt42_status));
    memset((void*)zdt42_results,0,sizeof(zdt42_results));
    memset((void*)&robot_can,0,sizeof(robot_can));
    tick=commands=stops=pulse_count=0;simulate_motion=true;
    dm4310.position_rad=-1.6f;dm4310.state=0;
    hiwonder_servo[0].loaded=0;hiwonder_servo[0].mode=1;
    fresh();
}
static void finish_cycle(void)
{
    while(pickup_cycle.state==PICKUP_STORE||pickup_cycle.state==PICKUP_PLACE||pickup_cycle.state==PICKUP_BOOT)
    {
        poll(20);
        assert(pickup_cycle.state!=PICKUP_FAULT);
        if(pickup_cycle.wait_ms)
        {
            assert(pickup_cycle.wait_ms==2000);
            uint32_t previous=commands,step=pickup_cycle.step;
            poll(1999);assert(commands==previous&&pickup_cycle.step==step&&pickup_cycle.wait_ms==1);
            poll(1);
        }
    }
    assert(pickup_cycle.state==PICKUP_DONE||pickup_cycle.state==PICKUP_WAIT_TRAY_HEIGHT);
}
int main(void)
{
    reset();assert(PickupCycle_StartBootPose());finish_cycle();
    assert(fabsf(dm4310.position_rad+1.63f)<0.001f);
    assert(pulse_count==1&&pulses[0]==2500&&commands==2);
    assert(!PickupCycle_StartPlace());assert(PickupCycle_StartStore());
    finish_cycle();assert(pickup_cycle.state==PICKUP_WAIT_TRAY_HEIGHT&&pickup_cycle.inventory==2);
    assert(commands==8&&pulse_count==2&&pulses[1]==1600);
    assert(fabsf(dm4310.position_rad+4.2f)<0.001f);
    assert(fabsf(zdt42_status[5].position_deg-(-2100)*360.0f/3200.0f)<0.01f);
    assert(fabsf(zdt42_status[4].position_deg-2000*360.0f/3200.0f)<0.01f);
    poll(20000);assert(commands==8&&gripper.pulse_us==1600);
    assert(!PickupCycle_StartPlace());PickupCycle_Cancel();assert(stops>0);
    reset();assert(PickupCycle_StartStore());poll(20);poll(500);poll(500);
    uint32_t before=commands;PickupCycle_Cancel();poll(20000);
    assert(pickup_cycle.state==PICKUP_IDLE&&stops&&commands==before);
    reset();assert(PickupCycle_StartStore());poll(20);poll(500);poll(500);
    tick+=1600;PickupCycle_Update();assert(pickup_cycle.state==PICKUP_FAULT&&pickup_cycle.fault==2);
    reset();simulate_motion=false;assert(PickupCycle_StartStore());
    for(unsigned i=0;i<1500&&pickup_cycle.state!=PICKUP_FAULT;i++)poll(20);
    assert(pickup_cycle.state==PICKUP_FAULT&&pickup_cycle.fault==5);
    puts("PASS: boot -1.63/open, confirmed pickup sequence, tray -4.2/-2100, lift 2000, 2s gaps, hold closed at uncalibrated tray height, cancel and faults");
}

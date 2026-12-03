#include "sg90_gripper.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t tick,pulse,writes;static bool enabled,init_ok=true,output_ok=true;
uint32_t HAL_GetTick(void){return tick;}
bool GripperHw_Init(void){enabled=false;return init_ok;}
bool GripperHw_Output(bool on,uint32_t us){++writes;enabled=on;pulse=us;return !on||output_ok;}
int main(void)
{
 Gripper_Init();assert(Gripper_IsReady()&&!enabled&&!gripper.enabled&&gripper.close_us==1500&&gripper.open_us==2500);
 tick=100;assert(Gripper_Command(2,0,600)==1&&enabled&&pulse==1500);
 tick=400;Gripper_Update();assert(pulse==1500&&gripper.moving); /* first activation must not jump back */
 tick=700;Gripper_Update();assert(!gripper.moving&&gripper.completed==1&&enabled);
 assert(Gripper_Command(3,0,600)==1);tick=1000;Gripper_Update();assert(pulse==2000);
 Gripper_Hold();tick=9000;Gripper_Update();assert(pulse==2000&&enabled&&!gripper.moving&&gripper.target_us==2000);
 GripperStatus prior=gripper;assert(Gripper_Command(1,499,1)==-1&&!memcmp((const void*)&gripper,&prior,sizeof(prior)));
 assert(Gripper_Command(1,2501,1)==-1&&Gripper_Command(2,0,30001)==-1);
 assert(Gripper_Command(2,0,0)==1&&pulse==1500&&enabled&&gripper.completed==2);
 assert(Gripper_Command(4,0,0)==1&&!enabled&&!gripper.enabled);
 assert(Gripper_Command(3,0,0)==1&&pulse==2500&&enabled);
 Gripper_LatchDisable();assert(!enabled&&gripper.latched&&!Gripper_IsReady()&&Gripper_Command(2,0,0)==-3);
 Gripper_Init();tick=UINT32_MAX-100U;assert(Gripper_Command(2,0,200)==1);tick=98;Gripper_Update();assert(gripper.moving);tick=99;Gripper_Update();assert(!gripper.moving&&gripper.completed==1&&enabled);
 output_ok=false;assert(Gripper_Command(3,0,0)==-10&&!gripper.enabled&&!enabled&&gripper.fault);output_ok=true;
 init_ok=false;Gripper_Init();assert(!Gripper_IsReady()&&Gripper_Command(2,0,0)==-10);
 puts("PASS: SG90 1500/2500 presets, boot off, first-enable pulse consistency, timed ramp, hold across idle, bounds, explicit off, latched disable, tick wrap and hardware failure");
}

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mission.c"
static uint32_t tick,dm_moves,axis_moves,servo_moves,line_starts,last_session;static bool ready=true,last_simulated;
volatile RobotCanCommand robot_can;
volatile LineFollowStatus line_follow;
volatile BlockVisionStatus block_vision;
volatile Zdt42Status zdt42_status[6];
volatile Zdt42Result zdt42_results[6];
volatile Dm4310Status dm4310;
volatile HiwonderServoStatus hiwonder_servo[2];
static bool block_on;static uint8_t expected;
uint32_t HAL_GetTick(void){return tick;}
bool GripperHw_Init(void){return true;}
bool GripperHw_Output(bool enabled,uint32_t pulse){(void)enabled;(void)pulse;return true;}
void Chassis_Stop(void){}
bool Chassis_IsReady(void){return ready;}
bool Zdt42_StopAllFast(void){return true;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t speed,int32_t pulses,uint8_t acceleration){(void)id;(void)speed;(void)pulses;(void)acceleration;if(a==ZDT42_MOVE_ABSOLUTE)axis_moves++;return true;}
bool Dm4310_SetPosition(float p,float speed){(void)p;(void)speed;dm_moves++;dm4310.motion_state=2;return true;}
bool Dm4310_Disable(void){return true;}
bool Dm4310_Hold(void){return true;}
int32_t HiwonderServo_Request(HiwonderAction a,uint32_t id,uint32_t pos,uint32_t duration){(void)id;(void)pos;(void)duration;if(a==HIWONDER_MOVE)servo_moves++;return 1;}
void LineFollow_Pause(void){}
void LineFollow_DiscardPausedInput(void){}
void LineFollow_SetSimulated(bool v){last_simulated=v;}
void LineFollow_SetSession(uint32_t id){last_session=id;}
void BlockVision_SetSession(uint32_t id){(void)id;}
bool LineFollow_SetSpeed(float v){return v>0;}
void LineFollow_Start(void){line_starts++;}
void LineFollow_Inject(int16_t e,uint8_t f){(void)e;(void)f;line_follow.last_frame_ms=tick;}
bool BlockVision_IsEnabled(void){return block_on;}
void BlockVision_SetEnabled(bool on){block_on=on;}
void BlockVision_BeginPhase(uint8_t p,uint8_t color,bool move,bool simulated){(void)color;(void)move;(void)simulated;expected=p;block_on=true;block_vision.phase=1;}
bool BlockVision_Inject(uint8_t p,uint8_t c,int16_t dx,int16_t dy,int16_t deg,uint8_t aligned,uint8_t state){(void)dx;(void)dy;(void)deg;(void)aligned;(void)state;if(p!=expected)return false;block_vision.color=c;return true;}
static void put(uint8_t*p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static int control(uint8_t op){uint8_t p[32]={26,op};return Mission_Command(26,p);}
static void advance(unsigned ms){tick+=ms;control(4);Gripper_Update();Mission_Update();}
static void aligned(uint8_t color){assert(mission.state==MISSION_ALIGN);block_vision.phase=2;block_vision.color=color;block_vision.last_frame_ms=tick;++block_vision.frames;Mission_Update();advance(260);assert(mission.state==MISSION_ACT||mission.state==MISSION_FAULT);}
static void finish_phase(unsigned phase,uint8_t color){assert(mission.phase==phase);Mission_Update();assert(mission.state==MISSION_ALIGN);aligned(color);assert(mission.state==MISSION_ACT);Mission_Update();}
static void group(unsigned g,unsigned count,const uint8_t*step){uint8_t p[32]={27};p[1]=(uint8_t)g;put(p+24,count);assert(Mission_Command(27,p)==1);for(unsigned i=0;i<count;i++){memcpy(p,step,32);p[0]=27;p[1]=(uint8_t)g;p[2]=(uint8_t)i;assert(Mission_Command(27,p)==1);}memset(p,0,32);p[0]=27;p[1]=(uint8_t)g;p[3]=255;assert(Mission_Command(27,p)==1);}
int main(int argc,char**argv){
 Gripper_Init();Mission_Init();assert(control(2)==-24);assert(control(1)==1);assert(mission.state==MISSION_ROUTE_PICK);
 Mission_OnRing(1,'R');assert(mission.rings==1);Mission_OnRing(1,'R');Mission_OnRing(0,'R');assert(mission.rings==1&&mission.duplicates==2);
 Mission_OnRing(2,'G');assert(mission.phase==1);finish_phase(1,'R');finish_phase(2,'G');finish_phase(3,'B');
 assert(mission.state==MISSION_ROUTE_DROP&&mission.inventory[0]=='R'&&mission.inventory[1]=='G'&&mission.inventory[2]=='B');
 Mission_OnRing(2,'G');assert(mission.rings==2);Mission_OnRing(3,'G');assert(mission.rings==3);Mission_OnRing(4,'B');assert(mission.target=='B');
 finish_phase(4,'B');assert(mission.inventory[2]==0&&mission.target=='R');finish_phase(5,'R');assert(mission.target=='G');finish_phase(6,'G');
 assert(mission.state==MISSION_DONE&&!mission.inventory[0]&&!mission.inventory[1]&&!mission.inventory[2]);assert(!dm_moves&&!axis_moves&&!servo_moves);
 assert(control(1)==1);tick+=2001;Mission_Update();assert(mission.state==MISSION_FAULT&&mission.fault==2);
 assert(control(1)==1);Mission_OnRing(9,'B');Mission_OnRing(10,'G');finish_phase(1,'R');Mission_Update();aligned('R');assert(mission.fault==6);
 Mission_Init();uint8_t step[32]={0};step[3]=8;put(step+20,5000);group(1,1,step);assert(control(1)==1);Mission_OnRing(1,'R');Mission_OnRing(2,'R');finish_phase(1,'R');Mission_Update();assert(mission.waiting_confirmation);advance(100);assert(mission.waiting_confirmation&&mission.phase==1);assert(control(5)==1);Mission_Update();Mission_Update();assert(mission.phase==2);
 Mission_Stop(0);Mission_Update();Mission_Init();
 step[3]=2;float target=.25f,speed=.5f;memcpy(step+8,&target,4);memcpy(step+12,&speed,4);put(step+20,15000);group(0,2,step);
 dm4310.online=1;dm4310.state=1;dm4310.updated_ms=tick;dm4310.position_rad=target;dm4310.received=1;
 uint8_t test[32]={26,6,0,165,1,1};assert(Mission_Command(26,test)==1);assert(mission.step==1);Mission_Update();assert(dm_moves==1);advance(50);assert(mission.step==1&&dm_moves==1);dm4310.received++;dm4310.updated_ms=tick;advance(1);dm4310.updated_ms=tick;advance(260);Mission_Update();assert(mission.state==MISSION_DONE&&mission.completed_steps==1&&dm_moves==1);
 Mission_Init();uint8_t p[32]={27,0,0,0};put(p+24,1);assert(Mission_Command(27,p)==1);p[3]=255;assert(Mission_Command(27,p)==-21);
 assert(control(1)==1);uint8_t input[32]={28,3,6,'R'};assert(Mission_Command(28,input)==-22);robot_can.disable_latched=1;Mission_Update();assert(mission.fault==1);
 if(argc==3){robot_can.disable_latched=0;Mission_Init();FILE*f=fopen(argv[1],"rb");assert(f);uint8_t packet[32];while(fread(packet,1,32,f)==32)assert(Mission_Command(27,packet)==1);fclose(f);unsigned long expected_hash;f=fopen(argv[2],"r");assert(f&&fscanf(f,"%lu",&expected_hash)==1);assert(mission.profile_mask==4095U&&mission.profile_hash==(uint32_t)expected_hash);for(unsigned gi=0;gi<12;gi++){unsigned long gh;assert(fscanf(f,"%lu",&gh)==1);assert(Mission_GroupHash(gi)==(uint32_t)gh);}fclose(f);puts("PASS: actual JavaScript action packets accepted by C firmware, all 12 groups and FNV profile hash match");}
 Mission_Init();robot_can.disable_latched=0;uint8_t follow[32]={26,10};float line_speed=80;memcpy(follow+8,&line_speed,4);ready=false;assert(Mission_Command(26,follow)==-23);ready=true;assert(Mission_Command(26,follow)==1);assert(robot_can.vision_enabled&&line_starts&&last_session==0&&!last_simulated&&!Mission_IsActive());Mission_OnRing(1,'R');assert(mission.rings==0);assert(control(0)==1&&!robot_can.vision_enabled);
 uint8_t wait_step[32]={0};wait_step[3]=4;put(wait_step+16,10);put(wait_step+20,1000);group(0,1,wait_step);uint8_t selected[32]={26,6,0,165};assert(Mission_Command(26,selected)==1);assert(mission.profile_mask==1U&&!robot_can.vision_enabled);Mission_Update();advance(15);Mission_Update();assert(mission.state==MISSION_DONE&&!robot_can.vision_enabled);assert(Mission_Command(26,follow)==1&&robot_can.vision_enabled);control(0);
 puts("PASS: standalone line start without ring tasks or mechanism readiness, independent one-group execution without 12-group setup, per-group hash, pause-before-group and manual-only resume");
 Mission_Init();Gripper_Init();uint8_t claw[32]={0};claw[3]=5;put(claw+8,800);put(claw+16,600);put(claw+20,5000);group(0,1,claw);
 assert(Mission_Command(26,selected)==1);Mission_Update();assert(gripper.enabled&&gripper.target_us==800&&!robot_can.vision_enabled);advance(599);assert(mission.state==MISSION_TEST_GROUP);advance(1);Mission_Update();assert(mission.state==MISSION_DONE&&gripper.enabled&&gripper.pulse_us==800&&!robot_can.vision_enabled);
 assert(Mission_Command(26,follow)==1&&robot_can.vision_enabled&&gripper.enabled);control(0);assert(gripper.enabled);
 Mission_Init();put(claw+8,2000);put(claw+16,1000);group(0,1,claw);assert(Mission_Command(26,selected)==1);Mission_Update();advance(300);uint32_t held=gripper.pulse_us;Mission_Stop(0);advance(10);assert(!gripper.moving&&gripper.enabled&&gripper.pulse_us==held&&!Mission_IsActive());
 puts("PASS: actual SG90 driver with mission type5, time-based completion, no invented servo feedback, hold on completion/line resume/stop, no retired ID8 stop deadlock");
 Mission_Init();uint8_t old_dm[32]={0};old_dm[3]=2;memcpy(old_dm+8,&target,4);memcpy(old_dm+12,&speed,4);put(old_dm+20,5000);group(0,1,old_dm);group(1,1,wait_step);assert(mission.profile_mask==3);Mission_InvalidateGimbalGroups();assert(mission.profile_mask==2&&Mission_GroupHash(0)==0&&Mission_GroupHash(1)!=0);
 puts("PASS: zero-point change invalidates only groups containing gimbal coordinates");
 dm4310.position_rad=target;dm4310.velocity_rad_s=0;baseline=dm4310.received;dm4310.received++;stable=false;
 dm4310.motion_state=1;assert(!Reached(old_dm));tick+=300;assert(!Reached(old_dm));
 dm4310.motion_state=2;assert(!Reached(old_dm));tick+=251;assert(Reached(old_dm));
 dm4310.motion_state=5;assert(!Reached(old_dm)&&mission.fault==4);
 puts("PASS: gimbal step cannot complete before trajectory ends; TX/timing abort stops its group");
 puts("PASS: four-ring full route, six phases, RGB inventory/held-first placement, duplicate/old rings, dry-run isolation, heartbeat loss, duplicate colors, manual confirmation, transactional upload, single-step and new-feedback completion");
}


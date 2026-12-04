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
#include "robot_pose.c"
static bool world_valid=true;
static int32_t last_pulses;static uint8_t last_axis;static float last_dm;
bool Dm4310_WorldToPosition(float a,float*out){if(!world_valid||!isfinite(a)||!out)return false;float delta=fmodf(a-180,360)*0.0174532925199433f;for(int j=0;j<9;j++){int k=j==0?0:j%2?(j+1)/2:-j/2;float q=-3.14f+delta+k*6.283185307179586f;if(Dm4310_PositionAllowed(q)){*out=q;return true;}}return false;}
float Dm4310_WorldDegrees(float q){return fmodf(180+(q+3.14f)*57.295779513f+720,360);}
volatile DmWorldConfig dm_world={-3.14f,180,1,1,1};
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*u,const uint8_t*p,uint16_t n,uint32_t t){(void)u;(void)p;(void)n;(void)t;return HAL_OK;}
static bool block_on;static uint8_t expected;
uint32_t HAL_GetTick(void){return tick;}
bool GripperHw_Init(void){return true;}
bool GripperHw_Output(bool enabled,uint32_t pulse){(void)enabled;(void)pulse;return true;}
void Chassis_Stop(void){}
bool Chassis_IsReady(void){return ready;}
bool Zdt42_StopAllFast(void){return true;}
bool Zdt42_Request(Zdt42Action a,uint8_t id,int32_t speed,int32_t pulses,uint8_t acceleration){(void)speed;(void)acceleration;last_axis=id;last_pulses=pulses;if(a==ZDT42_MOVE_ABSOLUTE)axis_moves++;return true;}
bool Dm4310_SetPosition(float p,float speed){last_dm=p;(void)speed;dm_moves++;return true;}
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
 StepExecution test_execution={0};
 /* Actual mission runner + actual robot_pose conversion: coordinate wire steps. */
 uint8_t w[32]={27,0,0,6};float a=180,v=1;memcpy(w+8,&a,4);memcpy(w+12,&v,4);put(w+20,5000);
 assert(ValidStep(w));a=NAN;memcpy(w+8,&a,4);assert(!ValidStep(w));a=180;memcpy(w+8,&a,4);world_valid=false;assert(!ValidStep(w));world_valid=true;
 dm4310.online=1;dm4310.state=1;dm4310.updated_ms=tick;dm4310.received=1;mission.mode=MISSION_INJECT_HARDWARE;mission.state=MISSION_TEST_GROUP;
 assert(Issue(w,&test_execution)&&fabsf(last_dm+3.14f)<1e-5f);dm4310.position_rad=-3.14f;assert(!Reached(w,&test_execution));dm4310.received++;assert(!Reached(w,&test_execution));tick+=251;dm4310.updated_ms=tick;assert(Reached(w,&test_execution));
 groups[0].count=1;groups[0].ready=true;memcpy(groups[0].raw[0],w,32);Mission_InvalidateGimbalGroups();assert(!groups[0].ready);
 w[3]=7;w[4]=6;w[6]=94;w[7]=1;float mm=116;memcpy(w+8,&mm,4);assert(!ValidStep(w));
 assert(RobotPose_ConfigureAxis(6,3200,8,100,0));assert(ValidStep(w));zdt42_status[5].received=1;assert(Issue(w,&test_execution)&&last_axis==6&&last_pulses==6400);
 zdt42_status[5].position_deg=720;zdt42_results[5]=ZDT42_RESULT_ACK;assert(!Reached(w,&test_execution));zdt42_status[5].received++;assert(!Reached(w,&test_execution));tick+=251;assert(Reached(w,&test_execution));
 w[4]=5;mm=30;memcpy(w+8,&mm,4);assert(!ValidStep(w));assert(RobotPose_ConfigureAxis(5,3200,-10,50,360));assert(ValidStep(w)&&Issue(w,&test_execution)&&last_axis==5&&last_pulses==9600);
 w[4]=6;mm=-1;memcpy(w+8,&mm,4);assert(!ValidStep(w));w[4]=4;assert(!ValidStep(w));
 world_valid=false;w[3]=6;w[4]=0;mission.state=MISSION_TEST_GROUP;assert(!Issue(w,&test_execution)&&mission.fault==4);world_valid=true;
 memset((void*)&dm4310,0,sizeof(dm4310));memset((void*)zdt42_status,0,sizeof(zdt42_status));memset((void*)zdt42_results,0,sizeof(zdt42_results));memset(robot_linear_axis,0,sizeof(robot_linear_axis));dm_moves=0;axis_moves=0;tick=0;
 puts("PASS: world/mm mission validation, actual axis conversion, frozen targets, fresh-feedback/stable completion, zero invalidation and missing-basis cancellation");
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
 step[3]=2;float target=-2.25f,speed=.5f;memcpy(step+8,&target,4);memcpy(step+12,&speed,4);put(step+20,15000);group(0,2,step);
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
 /* Newly added independent slots 5..12 must not depend on unrelated groups/devices. */
 for(unsigned gi=4;gi<12;gi++){
  Mission_Init();memset((void*)&dm4310,0,sizeof(dm4310));memset((void*)hiwonder_servo,0,sizeof(hiwonder_servo));memset((void*)zdt42_status,0,sizeof(zdt42_status));
  uint8_t coord[32]={0};coord[3]=7;coord[4]=6;coord[6]=94;coord[7]=1;coord[5]=250;float goal=108;memcpy(coord+8,&goal,4);put(coord+20,5000);assert(RobotPose_ConfigureAxis(6,3200,8,100,0));group(gi,1,coord);
  uint8_t query[32]={26,11};query[2]=(uint8_t)gi;assert(Mission_Command(26,query)==1&&Mission_QueriedGroup()==gi);assert(mission.profile_mask==(1U<<gi)&&Mission_GroupHash(gi));
  zdt42_status[5].online=1;zdt42_status[5].motor_flags=0;zdt42_status[5].updated_ms=tick;zdt42_status[5].received=1;
  uint8_t launch[32]={26,6};launch[2]=(uint8_t)gi;launch[3]=165;assert(Mission_Command(26,launch)==-23);zdt42_status[5].motor_flags=1;assert(Mission_Command(26,launch)==1);Mission_Update();assert(last_axis==6&&last_pulses==3200&&mission.group==gi);
  zdt42_status[5].position_deg=360;zdt42_results[5]=ZDT42_RESULT_ACK;advance(1);assert(mission.state==MISSION_TEST_GROUP);zdt42_status[5].received++;advance(1);zdt42_status[5].updated_ms=tick;advance(260);Mission_Update();assert(mission.state==MISSION_DONE&&!robot_can.vision_enabled);
 }
 puts("PASS: new groups5..12 independent upload/query/hash/run/completion, unrelated offline devices ignored, unenabled required axis correctly refused");

 /* Different motors are issued in one poll; the next batch waits for BOTH arrivals. */
 Mission_Init(); tick=100; robot_can.disable_latched=0; dm4310.safety_fault=0;
 memset((void*)zdt42_status,0,sizeof(zdt42_status));
 memset((void*)hiwonder_servo,0,sizeof(hiwonder_servo));
 for(unsigned i=4;i<6;i++){zdt42_status[i].online=1;zdt42_status[i].motor_flags=1;zdt42_status[i].updated_ms=tick;zdt42_status[i].received=10;}
 uint8_t begin[32]={27};put(begin+24,3);assert(Mission_Command(27,begin)==1);
 uint8_t pair[32]={27,0,0,1,5,250,94,1};float expected_deg=360;put(pair+8,3200);memcpy(pair+12,&expected_deg,4);put(pair+20,5000);assert(Mission_Command(27,pair)==1);
 pair[2]=1;pair[4]=6;pair[29]=1;assert(Mission_Command(27,pair)==1);
 pair[2]=2;pair[3]=4;pair[4]=0;pair[29]=0;put(pair+16,100);assert(Mission_Command(27,pair)==1);
 begin[3]=255;assert(Mission_Command(27,begin)==1);uint32_t moves_before=axis_moves;
 assert(Mission_Command(26,selected)==1);Mission_Update();assert(axis_moves==moves_before+2&&mission.step==0);
 zdt42_status[4].position_deg=360;zdt42_status[4].received++;zdt42_results[4]=ZDT42_RESULT_ACK;
 advance(1);advance(260);assert(mission.step==0&&axis_moves==moves_before+2);
 zdt42_status[5].position_deg=360;zdt42_status[5].received++;zdt42_results[5]=ZDT42_RESULT_ACK;
 advance(1);advance(260);assert(mission.step==2&&mission.completed_steps==2);
 Mission_Update();advance(100);Mission_Update();assert(mission.state==MISSION_DONE&&mission.completed_steps==3);
 /* Duplicate hardware, first-step join and confirmation inside a batch are rejected on seal. */
 Group invalid={0};invalid.count=2;invalid.raw[0][3]=1;invalid.raw[0][4]=5;invalid.raw[1][3]=7;invalid.raw[1][4]=5;invalid.raw[1][29]=1;assert(!ValidBatches(&invalid));
 invalid.raw[1][4]=6;assert(ValidBatches(&invalid));invalid.raw[0][29]=1;assert(!ValidBatches(&invalid));invalid.raw[0][29]=0;invalid.raw[1][3]=8;assert(!ValidBatches(&invalid));
 /* A single selected member never starts the rest of its parallel batch. */
 Mission_Init();groups[0]=invalid;groups[0].count=2;groups[0].raw[1][3]=1;groups[0].raw[1][4]=6;put(groups[0].raw[1]+20,5000);groups[0].ready=true;
 zdt42_status[5].updated_ms=tick;uint8_t isolated[32]={26,7,0,0,1,1};assert(Mission_Command(26,isolated)==1);Mission_Update();assert(batch_end==2&&mission.step==1);advance(300);Mission_Update();assert(mission.state==MISSION_DONE&&mission.completed_steps==1);
 puts("PASS: independent concurrent motor arrival contexts, wait-all barrier, no duplicate sends, conflicting batches rejected, single-step isolated");

 /* Run a selected batch from its second member, excluding preceding/following actions. */
 Mission_Init();groups[0].ready=true;groups[0].count=4;
 uint32_t old_grip=gripper.completed;uint32_t old_moves=axis_moves;
 for(unsigned j=0;j<4;j++){groups[0].raw[j][3]=5;put(groups[0].raw[j]+8,2500);put(groups[0].raw[j]+20,5000);}
 for(unsigned j=1;j<=2;j++){
  uint8_t *r=groups[0].raw[j];r[3]=1;r[4]=(uint8_t)(j+4);r[6]=94;r[7]=1;r[29]=(j==2);put(r+8,3200);float deg=360;memcpy(r+12,&deg,4);
  zdt42_status[j+3].online=1;zdt42_status[j+3].motor_flags=1;zdt42_status[j+3].updated_ms=tick;zdt42_status[j+3].received=20;zdt42_status[j+3].position_deg=0;
 }
 uint8_t selected_batch[32]={26,6,0,165,2,2};
 zdt42_status[4].motor_flags=0;assert(Mission_Command(26,selected_batch)==-23);zdt42_status[4].motor_flags=1;
 assert(Mission_Command(26,selected_batch)==1);assert(mission.step==1&&mission.group_count==3);Mission_Update();assert(axis_moves==old_moves+2&&gripper.completed==old_grip);
 for(unsigned j=4;j<6;j++){zdt42_status[j].received++;zdt42_status[j].position_deg=360;zdt42_results[j]=ZDT42_RESULT_ACK;}
 advance(1);advance(260);Mission_Update();assert(mission.state==MISSION_DONE&&mission.completed_steps==2&&gripper.completed==old_grip);
 selected_batch[4]=3;assert(Mission_Command(26,selected_batch)==-1);
 puts("PASS: selected batch expands backward/forward, checks every participating axis, executes exactly two members and excludes other batches");
 puts("PASS: four-ring full route, six phases, RGB inventory/held-first placement, duplicate/old rings, dry-run isolation, heartbeat loss, duplicate colors, manual confirmation, transactional upload, single-step and new-feedback completion");
}


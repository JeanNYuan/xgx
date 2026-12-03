#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "debug_uart.c"
volatile RobotCanCommand robot_can;
volatile GripperStatus gripper;
volatile Zdt42Status zdt42_status[ZDT42_MOTOR_COUNT];
volatile Zdt42Result zdt42_results[ZDT42_MOTOR_COUNT];
volatile Zdt42Bus zdt42_bus;
volatile Dm4310Status dm4310;
UART_HandleTypeDef huart1,huart2,huart3,huart4,huart5,huart6;
volatile HiwonderServoStatus hiwonder_servo[HIWONDER_SERVO_COUNT];
ChassisStrafeTrim chassis_strafe_trim[2];uint32_t chassis_trim_revision;float chassis_motion_config[6];
static unsigned servo_rx,servo_tx,servo_error;
bool HiwonderServo_OwnsUart(const UART_HandleTypeDef*u){return u==&huart5||u==&huart6;}
void HiwonderServo_RxCplt(UART_HandleTypeDef*u){(void)u;servo_rx++;}
void HiwonderServo_TxCplt(UART_HandleTypeDef*u){(void)u;servo_tx++;}
void HiwonderServo_UartError(UART_HandleTypeDef*u){(void)u;servo_error++;}
uint32_t Dm4310_GetSpecialId(void){return 1;}
static uint32_t tick,aborts,tx_count;
static UART_HandleTypeDef uart;
static uint8_t *rxptr;
static uint8_t transmitted[150][320];
static uint16_t sizes[150];
uint32_t HAL_GetTick(void){return tick;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){assert(u==&uart&&n==1);rxptr=p;u->RxState=1;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){assert(u==&uart&&tx_count<150);memcpy(transmitted[tx_count],p,n);sizes[tx_count++]=n;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *u){assert(u==&uart);aborts++;return HAL_OK;}
void RobotCan_LatchDisable(void){robot_can.disable_latched=1;robot_can.request=ROBOT_IDLE;}
static void execute(void){if(robot_can.request){robot_can.request=ROBOT_IDLE;robot_can.commands++;robot_can.accepted=1;}}
static void command(uint32_t seq,uint8_t action){uint8_t b[44]={0xA5,0x5A,1,0x10};Put32(b+4,seq);b[8]=32;b[10]=action;b[11]=5;uint16_t crc=Crc(b+2,40);b[42]=crc;b[43]=crc>>8;for(unsigned i=0;i<44;i++){*rxptr=b[i];HAL_UART_RxCpltCallback(&uart);}}
static void drain(void){while(tx_busy||tx_head!=tx_tail){if(tx_busy)HAL_UART_TxCpltCallback(&uart);DebugUart_Poll();}}
int main(void){
 DebugUart_Init(&uart);
 command(1,9);command(2,9);command(3,10);DebugUart_Poll();assert(awaiting&&robot_can.request==9&&debug_uart.valid_commands==1);execute();DebugUart_Poll();assert(robot_can.request==9&&debug_uart.valid_commands==2);execute();DebugUart_Poll();assert(robot_can.request==10&&debug_uart.valid_commands==3);execute();DebugUart_Poll();drain();assert(robot_can.commands==3);assert(tx_count==3);for(unsigned i=0;i<3;i++){assert(transmitted[i][3]==0x11&&transmitted[i][11]==1&&U32(transmitted[i]+4)==i+1);}
 command(3,10);DebugUart_Poll();drain();assert(robot_can.commands==3&&debug_uart.ack_replays==1&&tx_count==4);
 uint8_t status[292]={0};for(unsigned i=0;i<7;i++)Queue(0x20,0,status,sizeof(status));assert(debug_uart.telemetry_skipped==2);uint8_t ack[8]={9,1};assert(Queue(0x11,77,ack,sizeof(ack)));assert(Queue(0x11,78,ack,sizeof(ack)));drain();
 command(4,9);DebugUart_Poll();execute();DebugUart_Poll();assert(tx_busy);tick=101;DebugUart_Poll();assert(aborts==1&&debug_uart.tx_errors==1);drain();command(4,9);DebugUart_Poll();drain();assert(robot_can.commands==4&&debug_uart.ack_replays==2);assert(transmitted[tx_count-1][3]==0x11&&U32(transmitted[tx_count-1]+4)==4);
 command(5,9);DebugUart_Poll();command(6,8);execute();DebugUart_Poll();drain();assert(robot_can.disable_latched);
 hiwonder_servo[0].id=7;hiwonder_servo[1].id=8;hiwonder_servo[0].position=500;hiwonder_servo[0].voltage_mv=7400;hiwonder_servo[0].valid=31;
 tick=600;DebugUart_Poll();drain();bool servo_packet=false;for(unsigned i=0;i<tx_count;i++)if(transmitted[i][3]==34){assert(sizes[i]==180&&U32(transmitted[i]+10)==1&&U32(transmitted[i]+18)==7&&U32(transmitted[i]+30)==500&&U32(transmitted[i]+98)==8);servo_packet=true;}assert(servo_packet);
 uint8_t b[44]={0xA5,0x5A,1,0x10};Put32(b+4,99);b[8]=32;b[10]=20;b[11]=7;b[12]=0xE8;b[13]=3;Put32(b+18,625);uint16_t crc=Crc(b+2,40);b[42]=(uint8_t)crc;b[43]=(uint8_t)(crc>>8);for(unsigned i=0;i<44;i++){*rxptr=b[i];HAL_UART_RxCpltCallback(&uart);}DebugUart_Poll();assert(robot_can.request==ROBOT_SERVO_MOVE&&robot_can.address==7&&robot_can.servo_position==625&&robot_can.servo_duration_ms==1000);execute();DebugUart_Poll();drain();
 HAL_UART_RxCpltCallback(&huart5);HAL_UART_TxCpltCallback(&huart6);HAL_UART_ErrorCallback(&huart5);assert(servo_rx==1&&servo_tx==1&&servo_error==1);
 robot_can.disable_latched=0;uint8_t grip[44]={0xA5,0x5A,1,0x10};Put32(grip+4,100);grip[8]=32;grip[10]=29;grip[11]=2;Put32(grip+18,800);Put32(grip+22,600);crc=Crc(grip+2,40);grip[42]=(uint8_t)crc;grip[43]=(uint8_t)(crc>>8);for(unsigned i=0;i<44;i++){*rxptr=grip[i];HAL_UART_RxCpltCallback(&uart);}DebugUart_Poll();assert(robot_can.request==ROBOT_GRIPPER&&robot_can.gripper_operation==2&&robot_can.gripper_pulse_us==800&&robot_can.gripper_duration_ms==600);execute();DebugUart_Poll();drain();
 gripper.initialized=gripper.enabled=1;gripper.pulse_us=gripper.target_us=800;gripper.close_us=800;gripper.open_us=2000;tick=800;DebugUart_Poll();drain();bool grip_packet=false;for(unsigned i=0;i<tx_count;i++)if(transmitted[i][3]==36){assert(sizes[i]==76&&U32(transmitted[i]+10)==1);grip_packet=true;}assert(grip_packet);
 command(101,30);DebugUart_Poll();assert(robot_can.request==ROBOT_DM_SET_ZERO);execute();DebugUart_Poll();drain();dm4310.zero_state=2;dm4310.zero_count=1;dm4310.zero_requests=1;tick=1300;DebugUart_Poll();drain();bool zero_packet=false;for(unsigned i=0;i<tx_count;i++)if(transmitted[i][3]==37){assert(sizes[i]==44&&U32(transmitted[i]+10)==1);zero_packet=true;}assert(zero_packet);
 command(102,31);DebugUart_Poll();assert(robot_can.request==ROBOT_DM_ACCELERATION);execute();DebugUart_Poll();drain();dm4310.acceleration_rad_s2=2;dm4310.motion_state=1;dm4310.command_velocity_rad_s=.4f;tick=1500;DebugUart_Poll();drain();bool motion_packet=false;for(unsigned i=0;i<tx_count;i++)if(transmitted[i][3]==38){assert(sizes[i]==60&&U32(transmitted[i]+10)==1);motion_packet=true;}assert(motion_packet);
 puts("PASS: servo command routing, versioned telemetry, UART5/legacy-second-link callback dispatch;  batched commands, ACK replay without re-execution, ACK queue reserve, missing TX interrupt recovery, disable command");return 0;
}

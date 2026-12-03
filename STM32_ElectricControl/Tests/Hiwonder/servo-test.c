#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hiwonder_servo.c"
static uint32_t tick,tx_count,abort_count;
static UART_HandleTypeDef uart[2];
static uint8_t *rx[2];
static uint8_t tx_bytes[2048][16];
static uint8_t tx_size[2048],tx_port[2048];
static int position[2]={500,500};
static uint16_t voltage[2]={7400,7400};
static uint8_t load[2]={0,0},mode[2]={0,0};
static bool responding[2]={true,true},echo=true,complete=true;
typedef struct {uint8_t bytes[16],size;} Reply;
static Reply replies[2];
uint32_t HAL_GetTick(void){return tick;}
uint32_t HAL_UART_GetError(const UART_HandleTypeDef*u){return u->ErrorCode;}
static unsigned index_of(const UART_HandleTypeDef*u){assert(u==uart||u==uart+1);return u==uart?0:1;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*u,uint8_t*p,uint16_t n){assert(n==1);unsigned i=index_of(u);rx[i]=p;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef*u){(void)index_of(u);abort_count++;return HAL_OK;}
static void input(unsigned i,const uint8_t*b,unsigned n){for(unsigned j=0;j<n;j++){assert(rx[i]);*rx[i]=b[j];uart[i].RxState=HAL_UART_STATE_READY;HiwonderServo_RxCplt(&uart[i]);}}
static void reply(unsigned i,uint8_t cmd,const uint8_t*data,uint8_t n){Reply*r=&replies[i];r->bytes[0]=0x55;r->bytes[1]=0x55;r->bytes[2]=(uint8_t)(i+7);r->bytes[3]=n+3;r->bytes[4]=cmd;memcpy(r->bytes+5,data,n);uint8_t sum=0;for(unsigned j=2;j<n+5U;j++)sum=(uint8_t)(sum+r->bytes[j]);r->bytes[n+5U]=(uint8_t)~sum;r->size=n+6;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef*u,uint8_t*b,uint16_t n){
 unsigned i=index_of(u);assert(tx_count<2048&&n<=16&&n==b[3]+3U&&b[2]==i+7);
 unsigned sum=0;for(unsigned j=2;j<n;j++)sum+=b[j];assert((sum&255)==255);
 memcpy(tx_bytes[tx_count],b,n);tx_size[tx_count]=(uint8_t)n;tx_port[tx_count++]=(uint8_t)i;
 if(echo)input(i,b,n);
 if(n==6&&responding[i]){
  uint8_t d[4]={0};uint16_t value=0;uint8_t size=1;
  switch(b[4]){
   case POS:value=(uint16_t)position[i];size=2;break;
   case VIN:value=voltage[i];size=2;break;
   case TEMP:value=32;break;
   case LOAD_READ:value=load[i];break;
   case MODE_READ:value=mode[i];size=4;break;
   default:assert(b[4]==STOP);size=0;break;
  }
  if(size){d[0]=(uint8_t)value;d[1]=(uint8_t)(value>>8);reply(i,b[4],d,size);}
 }
 if(b[4]==LOAD_WRITE)load[i]=b[5];
 if(b[4]==MODE_WRITE)mode[i]=b[5];
 if(b[4]==MOVE)position[i]=b[5]|(b[6]<<8);
 if(complete)HiwonderServo_TxCplt(u);
 return HAL_OK;
}
static void step(unsigned ms){for(unsigned k=0;k<ms;k++){tick++;for(unsigned i=0;i<2;i++)if(replies[i].size){input(i,replies[i].bytes,replies[i].size);replies[i].size=0;}HiwonderServo_Poll();}}
static unsigned count_cmd(uint8_t cmd){unsigned count=0;for(unsigned i=0;i<tx_count;i++)count+=tx_bytes[i][4]==cmd;return count;}
int main(void){
 uart[0].RxState=uart[1].RxState=HAL_UART_STATE_READY;HiwonderServo_Init(&uart[0],&uart[1]);step(250);
 assert(hiwonder_servo[0].online&&hiwonder_servo[1].online&&hiwonder_servo[0].valid==31&&hiwonder_servo[1].valid==31);
 assert(count_cmd(MOVE)==0&&count_cmd(LOAD_WRITE)==0&&count_cmd(MODE_WRITE)==0);
 assert(hiwonder_servo[1].voltage_mv==7400&&hiwonder_servo[1].position==500&&hiwonder_servo[1].temperature_c==32);
 assert(HiwonderServo_Request(HIWONDER_MOVE,8,500,1000)==-9);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,8,0,0)==1);step(250);assert(hiwonder_servo[1].loaded==1);
 assert(HiwonderServo_Request(HIWONDER_MOVE,8,500,1000)==1);step(120);
 const uint8_t expected[]={0x55,0x55,8,7,1,0xF4,1,0xE8,3,0x0F};bool found=false;
 for(unsigned i=0;i<tx_count;i++)if(tx_bytes[i][4]==MOVE){assert(tx_port[i]==1&&tx_size[i]==sizeof(expected)&&!memcmp(tx_bytes[i],expected,sizeof(expected)));found=true;}
 assert(found&&count_cmd(MOVE)==1&&hiwonder_servo[1].result==2);step(500);assert(count_cmd(MOVE)==1);
 assert(HiwonderServo_Request(HIWONDER_MOVE,8,1001,1000)==-1&&HiwonderServo_Request(HIWONDER_MOVE,8,500,30001)==-1);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,9,0,0)==-1);
 voltage[1]=11830;step(250);assert(hiwonder_servo[1].voltage_mv==11830);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,8,0,0)==1);step(250);
 assert(HiwonderServo_Request(HIWONDER_MOVE,8,510,1000)==1);step(250);assert(position[1]==510);
 assert(HiwonderServo_Request(HIWONDER_UNLOAD,8,0,0)==1);step(250);assert(!hiwonder_servo[1].loaded);
 voltage[1]=7400;step(250);responding[0]=false;step(1700);
 assert(!hiwonder_servo[0].online&&hiwonder_servo[1].online&&hiwonder_servo[0].timeouts);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,7,0,0)==-7);
 responding[0]=true;step(250);assert(hiwonder_servo[0].online);
 /* Ignore echoes and reject corrupt replies. Signed position is retained. */
 uint32_t before=hiwonder_servo[0].received;uint8_t corrupt[]={0x55,0x55,7,5,28,0,0,0};input(0,corrupt,sizeof(corrupt));HiwonderServo_Poll();assert(hiwonder_servo[0].received==before&&hiwonder_servo[0].bad_frames);
 position[0]=-20;step(250);assert(hiwonder_servo[0].position==-20);position[0]=500;
 complete=false;step(100);assert(abort_count&&hiwonder_servo[0].tx_errors);complete=true;step(250);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,7,0,0)==1);step(250);
 assert(HiwonderServo_Request(HIWONDER_MOVE,7,550,1000)==1);unsigned moves=count_cmd(MOVE);
 HiwonderServo_LatchDisable();step(500);assert(count_cmd(MOVE)==moves&&!load[0]&&!load[1]);
 assert(HiwonderServo_Request(HIWONDER_ENABLE,7,0,0)==-3&&HiwonderServo_Request(HIWONDER_MOVE,8,500,1000)==-3);
 puts("PASS: two independent links, boot read-only, byte-exact legacy frames, echo/checksum parsing, feedback, voltage diagnostics, offline/mode guards, single-shot movement, TX timeout, emergency queue cancellation and torque unload");
}

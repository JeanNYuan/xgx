#include "sg90_test_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
    Sg90State s;Sg90_Init(&s);assert(!s.enabled&&s.frequency_hz==50&&s.pulse_us==1500&&s.period_us==20000);
    Sg90Reply r=Sg90_Command(&s,"SG90,1,GET",100);assert(!r.code&&!r.changed&&!s.enabled);
    r=Sg90_Command(&s,"SG90,2,PWM,50,1500,1",200);assert(!r.code&&r.changed&&s.enabled&&s.period_us==20000);
    assert(!Sg90_Expire(&s,1699));assert(!Sg90_Command(&s,"SG90,3,PING",1699).code);assert(!Sg90_Expire(&s,3000));
    assert(Sg90_Expire(&s,3199)&&!s.enabled&&s.fault==1);
    r=Sg90_Command(&s,"SG90,4,PWM,60,1000,1",4000);assert(!r.code&&s.period_us==16667&&s.fault==0);
    const char*bad[]={"SG90,1,PWM,0,1500,1","SG90,2,PWM,201,1500,1","SG90,3,PWM,50,499,1","SG90,4,PWM,50,2501,1","SG90,5,PWM,50,1500,2","SG90,6,PWM,-50,1500,1","SG90,7,PWM,50.0,1500,1","SG90,8,PWM,4294967296,1500,1","SG90,9,PWM,50,1500,1,trailer","SG90,10,PWM,50,1500","OTHER,11,OFF","SG90,12,OFF,trailer","SG90,13,PING,x","SG90,no,OFF"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++){Sg90State before=s;r=Sg90_Command(&s,bad[i],5000);assert(r.code<0&&!r.changed&&!memcmp(&s,&before,sizeof(s)));}
    assert(!Sg90_Command(&s,"SG90,20,OFF",5100).code&&!s.enabled);
    assert(!Sg90_Command(&s,"SG90,21,PING",5200).code&&!s.enabled);
    assert(!Sg90_Command(&s,"SG90,22,PWM,20,500,0",5300).code&&s.period_us==50000&&!s.enabled);
    assert(!Sg90_Command(&s,"SG90,23,PWM,200,2500,1",UINT32_MAX-1000U).code&&s.period_us==5000);
    assert(!Sg90_Expire(&s,498));assert(Sg90_Expire(&s,499)&&!s.enabled);
    puts("PASS: boot PWM off, GET/PING do not enable, accepted frequency/pulse period math, transactional malformed/range rejection, OFF, heartbeat timeout and tick wrap");
}

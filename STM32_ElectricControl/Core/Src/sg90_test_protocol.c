#include "sg90_test_protocol.h"
#include <string.h>
#include <limits.h>

static bool Number(const char *s, uint32_t *result)
{
    uint32_t value=0;
    if(!*s)return false;
    for(;*s;s++){
        if(*s<'0'||*s>'9')return false;
        uint32_t digit=(uint32_t)(*s-'0');
        if(value>(UINT32_MAX-digit)/10U)return false;
        value=value*10U+digit;
    }
    *result=value;return true;
}
void Sg90_Init(volatile Sg90State *s)
{
    s->enabled=0;s->frequency_hz=50;s->pulse_us=1500;s->period_us=20000;
    s->fault=0;s->last_touch_ms=0;s->commands=0;s->rx_errors=0;
}
Sg90Reply Sg90_Command(volatile Sg90State *s,const char *line,uint32_t now)
{
    Sg90Reply r={0,-1,false};char copy[96],*fields[6];unsigned count=1;
    size_t length=strlen(line);if(length>=sizeof(copy))return r;
    memcpy(copy,line,length+1);fields[0]=copy;
    for(char *p=copy;*p;p++)if(*p==','){
        if(count==6)return r;
        *p=0;fields[count++]=p+1;
    }
    if(count<3||strcmp(fields[0],"SG90")||!Number(fields[1],&r.sequence))return r;
    if(!strcmp(fields[2],"PWM")&&count==6){
        uint32_t frequency,pulse,enabled;
        if(!Number(fields[3],&frequency)||!Number(fields[4],&pulse)||!Number(fields[5],&enabled)||frequency<20||frequency>200||pulse<500||pulse>2500||enabled>1){r.code=-2;return r;}
        s->frequency_hz=frequency;s->period_us=(1000000U+frequency/2U)/frequency;
        s->pulse_us=pulse;s->enabled=enabled;s->fault=0;s->last_touch_ms=now;r.changed=true;
    }else if(!strcmp(fields[2],"OFF")&&count==3){s->enabled=0;s->fault=0;r.changed=true;}
    else if(!strcmp(fields[2],"PING")&&count==3){if(s->enabled)s->last_touch_ms=now;}
    else if(strcmp(fields[2],"GET")||count!=3)return r;
    ++s->commands;r.code=0;return r;
}
bool Sg90_Expire(volatile Sg90State *s,uint32_t now)
{
    if(s->enabled&&(uint32_t)(now-s->last_touch_ms)>=1500U){s->enabled=0;s->fault=1;return true;}
    return false;
}

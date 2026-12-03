#ifndef CONTROL_MODE_H
#define CONTROL_MODE_H
#include <stdint.h>
enum {CONTROL_MANUAL=0,CONTROL_LINE=1,CONTROL_AUTO=2,CONTROL_GROUP=3,CONTROL_ALIGN=4};
typedef struct {uint32_t mode,stage,revision,changed_ms,wait_ms,reason;float approach_speed,cruise_speed;} ControlModeStatus;
extern volatile ControlModeStatus control_mode;
void ControlMode_Init(void);
void ControlMode_Release(void);
void ControlMode_Claim(uint32_t owner);
int32_t ControlMode_Select(uint32_t mode,float speed,float cruise);
void ControlMode_Update(void);
extern volatile uint32_t middle_watch_debug;
#endif

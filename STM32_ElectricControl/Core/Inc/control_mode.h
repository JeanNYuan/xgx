#ifndef CONTROL_MODE_H
#define CONTROL_MODE_H
#include <stdint.h>

/* Values are wire-compatible with the existing host telemetry. */
enum
{
    CONTROL_MANUAL = 0,
    CONTROL_LINE,
    CONTROL_AUTO,
    CONTROL_GROUP,
    CONTROL_ALIGN
};
/* Requests on the mode-selection command; values remain wire-compatible. */
enum
{
    CONTROL_REQUEST_HEARTBEAT = 3,
    CONTROL_REQUEST_ORIGINAL_ROUTE = 4
};

typedef enum
{
    AUTO_IDLE = 0,
    AUTO_WAIT_VISION,
    AUTO_APPROACH_BLOCK,
    AUTO_ALIGN_BLOCK,
    AUTO_HOLD_BLOCK, /* Wire value 4: now performs pickup and tray storage. */
    AUTO_FOLLOW_RING,
    AUTO_ALIGN_RING,
    AUTO_FINISHED,
    AUTO_PLACE_BLOCK
} AutoStage;
typedef struct
{
    uint32_t mode, stage, revision, changed_ms, wait_ms, reason;
    uint32_t original_route;
    float approach_speed, cruise_speed;
} ControlModeStatus;

extern volatile ControlModeStatus control_mode;
/* Compatibility telemetry word. Derived from stages; never used to control. */
extern volatile uint32_t middle_watch_debug;
void ControlMode_Init(void);
void ControlMode_StartBootAuto(void);
void ControlMode_Release(void);
void ControlMode_Claim(uint32_t owner);
int32_t ControlMode_Select(uint32_t mode, float speed, float cruise);
void ControlMode_Update(void);
#endif

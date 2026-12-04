#ifndef DM4310_H
#define DM4310_H
#include <stdbool.h>
#include "stm32f4xx_hal.h"

/* dmBots/motor-sdk protocol. POS_VEL uses rad and positive rad/s limit. */
/* No chassis-specific angle window. Match the current feedback encoding. */
#define DM4310_MIN_RAD (-12.5f)
#define DM4310_MAX_RAD (12.5f)
static inline bool Dm4310_PositionAllowed(float q)
{
    return q >= DM4310_MIN_RAD && q <= DM4310_MAX_RAD;
}
typedef struct
{
    float reference_rad, reference_deg, direction;
    uint32_t revision, valid;
} DmWorldConfig;
extern volatile DmWorldConfig dm_world;
float Dm4310_WorldDegrees(float motor_rad);
bool Dm4310_WorldToPosition(float degrees, float *motor_rad);
bool Dm4310_SetWorldPosition(float degrees, float speed);
int32_t Dm4310_SetWorldConfig(float reference_rad, float reference_deg, float direction);
#define DM4310_CAN_ID 1U
#define DM4310_BITRATE 1000000U
#ifndef DM4310_SPECIAL_ID
#define DM4310_SPECIAL_ID DM4310_CAN_ID
#endif
typedef struct
{
    uint32_t online, received, updated_ms, feedback_id, tx_frames, tx_errors;
    uint32_t state;
    float position_rad, velocity_rad_s, torque_nm;
    uint32_t mos_temperature, rotor_temperature;
    /* Latched until MCU reset: 1 lower limit,2 wrong direction,3 route overshoot,
       4 feedback timeout,5 coordinate jump,6 unexpected motor disable/fault. */
    uint32_t safety_fault, safety_count;
    float safety_position_rad, safety_target_rad;
    HAL_StatusTypeDef start_status;
    uint32_t zero_state, zero_count, zero_requests,
        zero_sent_ms; /* 0 idle,1 waiting,2 near-zero feedback,3 timeout,4 canceled */
} Dm4310Status;
extern volatile Dm4310Status dm4310;
HAL_StatusTypeDef Dm4310_Init(CAN_HandleTypeDef *can);
bool Dm4310_SetSpecialId(uint32_t id);
uint32_t Dm4310_GetSpecialId(void);
bool Dm4310_Enable(void);
bool Dm4310_SetPosition(float position_rad, float velocity_limit_rad_s);
bool Dm4310_Disable(void);
bool Dm4310_Hold(void);       /* Hold fresh feedback position directly. */
int32_t Dm4310_SetZero(void); /* One-shot, disabled+stationary+fresh feedback required. */
void Dm4310_LatchDisable(void);
void Dm4310_Poll(void);
#endif

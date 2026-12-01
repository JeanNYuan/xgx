#ifndef ZDT42_CAN_H
#define ZDT42_CAN_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

#define ZDT42_MOTOR_COUNT 6U
#define ZDT42_CHASSIS_COUNT 4U
#define ZDT42_MOTOR_ENABLED 0x01U
#define ZDT42_MOTOR_STALL_FLAGS 0x0CU

#ifndef ZDT42_CAN_BITRATE
#define ZDT42_CAN_BITRATE 1000000U
#endif

#define ZDT42_QUERY_COMPARE 2

#ifndef ZDT42_QUERY_TX_ONLY
#define ZDT42_QUERY_TX_ONLY 0
#endif

typedef enum
{
    ZDT42_IDLE = 0,
    ZDT42_ENABLE = 1,
    ZDT42_DISABLE = 2,
    ZDT42_SPEED = 3,
    ZDT42_MOVE_RELATIVE = 4,
    ZDT42_STOP = 5,
    ZDT42_MOVE_ABSOLUTE = 6,
    ZDT42_MOVE_INCREMENT = 7 /* Relative to previous target: protocol mode 0. */
} Zdt42Action;

typedef enum
{
    ZDT42_RESULT_IDLE = 0,
    ZDT42_RESULT_SENT = 1,
    ZDT42_RESULT_ACK = 2,
    ZDT42_RESULT_BAD_ARGUMENT = -1,
    ZDT42_RESULT_NO_STATUS = -2,
    ZDT42_RESULT_NOT_READY = -3,
    ZDT42_RESULT_TX_ERROR = -4,
    ZDT42_RESULT_TIMEOUT = -5,
    ZDT42_RESULT_REJECTED = -6
} Zdt42Result;

typedef struct
{
    uint32_t online;
    uint32_t received;
    uint32_t timeouts;
    uint32_t updated_ms;
    uint16_t bus_mv;
    uint16_t phase_ma;
    uint16_t encoder;
    int32_t speed_rpm;
    float target_deg;
    float position_deg;
    float error_deg;
    uint8_t home_flags;
    uint8_t motor_flags;
    uint8_t last_reply_code;
    uint8_t last_reply_status;
    uint32_t position_done_count;
} Zdt42Status;

typedef struct
{
    uint32_t address;
    int32_t speed_units;
    int32_t relative_pulses;
    uint32_t acceleration;
    Zdt42Action request;
    Zdt42Result result;
} Zdt42Command;

typedef struct
{
    uint32_t start_step;
    HAL_StatusTypeDef start_status;
    uint32_t bitrate;
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t bad_replies;
    uint32_t esr;
    uint32_t pclk1_hz;
    uint32_t btr;
    uint32_t msr;
    uint32_t last_query_id;
    uint32_t tx_ok;
    uint32_t tx_failed;
    uint32_t last_error_lec;
} Zdt42Bus;

extern volatile Zdt42Status zdt42_status[ZDT42_MOTOR_COUNT];
extern volatile Zdt42Command zdt42_command;
extern volatile Zdt42Bus zdt42_bus;
extern volatile Zdt42Result zdt42_results[ZDT42_MOTOR_COUNT];

HAL_StatusTypeDef Zdt42_ConfigureCan(CAN_HandleTypeDef *hcan);
void Zdt42_Start(CAN_HandleTypeDef *hcan);
void Zdt42_Poll(void);
/* Cancel queued motion and service driver disable requests until reset. */
void Zdt42_LatchDisable(void);
bool Zdt42_Request(Zdt42Action action, uint8_t address, int32_t speed_units,
                   int32_t relative_pulses, uint8_t acceleration);

/* Immediate stop: writes FE 98 00 6B into the CAN transmit mailboxes for all
   four chassis motors with register writes only -- no HAL locks, no scheduler slot, no
   state machine -- so it is safe to call from an interrupt handler. Bounded
   mailbox wait, so a wedged bus cannot hang the caller. Returns true if every
   motor's frame was queued.

   KEY0 uses Zdt42_LatchDisable() to remove torque via F3 instead. */
bool Zdt42_StopAllFast(void);

#endif

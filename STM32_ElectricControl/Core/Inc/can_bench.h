#ifndef CAN_BENCH_H
#define CAN_BENCH_H

#include "stm32f4xx_hal.h"

typedef enum
{
    CAN_BENCH_LOOPBACK_NOT_RUN = 0U,
    CAN_BENCH_LOOPBACK_PASS,
    CAN_BENCH_LOOPBACK_CONFIG_FAILED,
    CAN_BENCH_LOOPBACK_START_FAILED,
    CAN_BENCH_LOOPBACK_TX_FAILED,
    CAN_BENCH_LOOPBACK_RX_TIMEOUT,
    CAN_BENCH_LOOPBACK_RX_INVALID
} CanBenchLoopbackResult;

typedef struct
{
    uint32_t start_step;
    HAL_StatusTypeDef start_status;
    uint32_t mode;
    uint32_t pclk1_hz;
    uint32_t tx_queued;
    uint32_t tx_done;
    uint32_t tx_queue_error;
    uint32_t rx_count;
    uint32_t rx_read_error;
    uint32_t rx_id;
    uint32_t rx_dlc;
    uint8_t rx_data[8];
    uint32_t error_count;
    uint32_t hal_error_bits;
    uint32_t esr;
    uint32_t tec;
    uint32_t rec;
    uint32_t start_attempts;
    uint32_t rx_level;
    CanBenchLoopbackResult loopback_result;
    uint32_t pin_samples;
    uint32_t tx_pin_active; /* Sample windows with a TX pad level change. */
    uint32_t rx_pin_active; /* Sample windows with an RX pad level change. */
} CanBenchStats;

extern volatile CanBenchStats can1_bench;
extern volatile CanBenchStats can2_bench;

void CAN_Bench_Start(void);
void CAN_Bench_Poll(void);
#if defined(ZDT42_MOTOR_TARGET)
void CAN_Bench_PollQueryComparison(void);
#endif

#endif

#include "can_bench.h"
#include "can.h"
#include <string.h>

/* HAL test flow adapted from robowalker_train/01_electrical/03_motor_control/02_test_can. */
#define BENCH_INTERVAL_MS 500U
#define BENCH_FILTER_IDE_AND_RTR_MASK 0x0006U
#define BENCH_CAN2_START_BANK 14U
#define BENCH_STARTED 4U
#define BENCH_LOOPBACK_TIMEOUT_MS 10U
#define BENCH_PIN_SAMPLE_US 250U

typedef struct
{
    CAN_HandleTypeDef *handle;
    volatile CanBenchStats *stats;
    uint32_t filter_bank;
    uint32_t rx_id;
    uint32_t normal_tx_id;
#if !defined(ZDT42_MOTOR_TARGET)
    GPIO_TypeDef *port;
    uint16_t tx_pin;
    uint16_t rx_pin;
#endif
    uint8_t tx_sequence;
    uint8_t filter_configured;
} CanBenchChannel;

volatile CanBenchStats can1_bench;
volatile CanBenchStats can2_bench;

static CanBenchChannel can1 = {
    .handle = &hcan1,
    .stats = &can1_bench,
    .filter_bank = 0U,
    .rx_id = 0x114U,
    .normal_tx_id = 0x321U,
#if !defined(ZDT42_MOTOR_TARGET)
    .port = GPIOA,
    .tx_pin = GPIO_PIN_12,
    .rx_pin = GPIO_PIN_11
#endif
};
static CanBenchChannel can2 = {
    .handle = &hcan2,
    .stats = &can2_bench,
    .filter_bank = BENCH_CAN2_START_BANK,
    .rx_id = 0x115U,
    .normal_tx_id = 0x322U,
#if !defined(ZDT42_MOTOR_TARGET)
    .port = GPIOB,
    .tx_pin = GPIO_PIN_13,
    .rx_pin = GPIO_PIN_12
#endif
};
static uint32_t last_tx_tick;
static uint8_t send_can2_next;
#if !defined(ZDT42_MOTOR_TARGET)
static uint32_t pin_sample_cycles;
#endif

static CanBenchChannel *CAN_Bench_Channel(CAN_HandleTypeDef *hcan)
{
    if (hcan == can1.handle)
    {
        return &can1;
    }
    if (hcan == can2.handle)
    {
        return &can2;
    }
    return NULL;
}

static HAL_StatusTypeDef CAN_Bench_ConfigureFilter(const CanBenchChannel *channel)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterIdHigh = channel->rx_id << 5;
    filter.FilterMaskIdHigh = 0x7FFU << 5;
    filter.FilterMaskIdLow = BENCH_FILTER_IDE_AND_RTR_MASK;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterBank = channel->filter_bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = BENCH_CAN2_START_BANK;
    return HAL_CAN_ConfigFilter(channel->handle, &filter);
}

#if !defined(ZDT42_MOTOR_TARGET)
static CanBenchLoopbackResult CAN_Bench_CheckLoopback(const CanBenchChannel *channel)
{
    CAN_HandleTypeDef *hcan = channel->handle;
    const uint8_t pattern[8] = {0xA5U, 0x5AU, 0xF4U, 0x07U, 0x55U, 0xAAU, 0x12U, 0x34U};
    const CAN_TxHeaderTypeDef tx_header = {
        .StdId = channel->rx_id,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = sizeof(pattern),
        .TransmitGlobalTime = DISABLE
    };
    CAN_RxHeaderTypeDef rx_header;
    uint8_t data[sizeof(pattern)];
    uint32_t mailbox;
    uint32_t started;

    if (HAL_CAN_Init(hcan) != HAL_OK || CAN_Bench_ConfigureFilter(channel) != HAL_OK)
    {
        return CAN_BENCH_LOOPBACK_CONFIG_FAILED;
    }

    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        return CAN_BENCH_LOOPBACK_START_FAILED;
    }

    if (HAL_CAN_AddTxMessage(hcan, &tx_header, pattern, &mailbox) != HAL_OK)
    {
        return CAN_BENCH_LOOPBACK_TX_FAILED;
    }

    started = HAL_GetTick();
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) == 0U)
    {
        if ((HAL_GetTick() - started) >= BENCH_LOOPBACK_TIMEOUT_MS)
        {
            return CAN_BENCH_LOOPBACK_RX_TIMEOUT;
        }
    }

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, data) != HAL_OK ||
        rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
        rx_header.StdId != channel->rx_id || rx_header.DLC != sizeof(pattern) ||
        memcmp(data, pattern, sizeof(pattern)) != 0)
    {
        return CAN_BENCH_LOOPBACK_RX_INVALID;
    }

    return CAN_BENCH_LOOPBACK_PASS;
}

static void CAN_Bench_TestControllers(void)
{
    const uint32_t can1_mode = hcan1.Init.Mode;
    const uint32_t can2_mode = hcan2.Init.Mode;

    hcan1.Init.Mode = CAN_MODE_SILENT_LOOPBACK;
    hcan2.Init.Mode = CAN_MODE_SILENT_LOOPBACK;
    can1_bench.loopback_result = CAN_Bench_CheckLoopback(&can1);
    can2_bench.loopback_result = CAN_Bench_CheckLoopback(&can2);
    hcan1.Init.Mode = can1_mode;
    hcan2.Init.Mode = can2_mode;

    /* Clear both controllers and the shared filter banks after self-test.
       Normal startup configures the filters again. */
    __HAL_RCC_CAN2_FORCE_RESET();
    __HAL_RCC_CAN1_FORCE_RESET();
    __HAL_RCC_CAN1_RELEASE_RESET();
    __HAL_RCC_CAN2_RELEASE_RESET();
}

static void CAN_Bench_EnablePinSampling(void)
{
    uint32_t cycles;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycles = DWT->CYCCNT;
    __NOP();
    __NOP();
    if (DWT->CYCCNT != cycles)
    {
        pin_sample_cycles = (HAL_RCC_GetHCLKFreq() / 1000000U) * BENCH_PIN_SAMPLE_US;
    }
}
#endif

static HAL_StatusTypeDef CAN_Bench_StartChannel(CanBenchChannel *channel)
{
    CAN_HandleTypeDef *hcan = channel->handle;
    volatile CanBenchStats *stats = channel->stats;
    HAL_StatusTypeDef status;

    ++stats->start_attempts;
    stats->mode = hcan->Init.Mode;
    stats->pclk1_hz = HAL_RCC_GetPCLK1Freq();

    /* Reinitialize after the self-test reset or after a start timeout.
       HAL_CAN_Init preserves the other controller's shared filters. */
    stats->start_step = 0U;
    status = HAL_CAN_Init(hcan);
    if (status != HAL_OK)
    {
        return status;
    }

    if (channel->filter_configured == 0U)
    {
        stats->start_step = 1U;
        status = CAN_Bench_ConfigureFilter(channel);
        if (status != HAL_OK)
        {
            return status;
        }
        channel->filter_configured = 1U;
    }

    stats->start_step = 2U;
    status = HAL_CAN_Start(hcan);
    if (status != HAL_OK)
    {
        return status;
    }

    stats->start_step = 3U;
    status = HAL_CAN_ActivateNotification(hcan,
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
        CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_ERROR | CAN_IT_ERROR_WARNING |
        CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
    if (status != HAL_OK)
    {
        (void)HAL_CAN_Stop(hcan);
        return status;
    }

    stats->start_step = BENCH_STARTED;
    return HAL_OK;
}

static void CAN_Bench_UpdateChannel(CanBenchChannel *channel)
{
    CAN_HandleTypeDef *hcan = channel->handle;
    volatile CanBenchStats *stats = channel->stats;
    uint32_t esr;

    if (stats->start_step != BENCH_STARTED)
    {
        stats->start_status = CAN_Bench_StartChannel(channel);
        if (stats->start_status != HAL_OK)
        {
            stats->hal_error_bits |= HAL_CAN_GetError(hcan);
        }
    }

    esr = hcan->Instance->ESR;
    stats->esr = esr;
    stats->tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
    stats->rec = (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
    stats->rx_level = (hcan->Instance->MSR & CAN_MSR_RX) >> CAN_MSR_RX_Pos;
}

void CAN_Bench_Start(void)
{
#if !defined(ZDT42_MOTOR_TARGET)
    CAN_Bench_TestControllers();
    CAN_Bench_EnablePinSampling();
#endif
    CAN_Bench_UpdateChannel(&can1);
    CAN_Bench_UpdateChannel(&can2);
    last_tx_tick = HAL_GetTick();
    send_can2_next = 0U;
}

static HAL_StatusTypeDef CAN_Bench_QueueFrame(CanBenchChannel *channel,
                                            const CAN_TxHeaderTypeDef *header, const uint8_t *data)
{
    uint32_t mailbox;

#if !defined(ZDT42_MOTOR_TARGET)
    if (pin_sample_cycles != 0U && channel->handle->Init.Mode == CAN_MODE_NORMAL)
    {
        const uint32_t irq_state = __get_PRIMASK();
        uint32_t initial_levels;
        uint32_t changed_pins = 0U;
        HAL_StatusTypeDef status;

        /* Pad inputs remain readable in CAN alternate-function mode. Keep the
           transmit ISR from interrupting the first samples around the start bit. */
        __disable_irq();
        initial_levels = channel->port->IDR;
        status = HAL_CAN_AddTxMessage(channel->handle, header, data, &mailbox);
        if (status == HAL_OK)
        {
            const uint32_t started = DWT->CYCCNT;
            /* The iteration limit also bounds the window if a debugger stops CYCCNT. */
            for (uint32_t n = 0U; n < pin_sample_cycles / 4U; ++n)
            {
                changed_pins |= channel->port->IDR ^ initial_levels;
                if ((DWT->CYCCNT - started) >= pin_sample_cycles)
                {
                    break;
                }
            }
        }
        __set_PRIMASK(irq_state);

        if (status == HAL_OK)
        {
            ++channel->stats->pin_samples;
            if ((changed_pins & channel->tx_pin) != 0U)
            {
                ++channel->stats->tx_pin_active;
            }
            if ((changed_pins & channel->rx_pin) != 0U)
            {
                ++channel->stats->rx_pin_active;
            }
        }
        return status;
    }
#endif

    return HAL_CAN_AddTxMessage(channel->handle, header, data, &mailbox);
}

static void CAN_Bench_PollChannel(CanBenchChannel *channel)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0xA5U, 0x5AU, 0U, 0x22U, 0x33U, 0x44U, 0x55U, 0xAAU};
    CAN_HandleTypeDef *hcan = channel->handle;
    volatile CanBenchStats *stats = channel->stats;

    CAN_Bench_UpdateChannel(channel);
    if (stats->start_step != BENCH_STARTED || (stats->esr & CAN_ESR_BOFF) != 0U ||
        hcan->Init.Mode == CAN_MODE_SILENT)
    {
        return;
    }

    header.StdId = (hcan->Init.Mode == CAN_MODE_NORMAL) ?
                   channel->normal_tx_id : channel->rx_id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = sizeof(data);
    header.TransmitGlobalTime = DISABLE;
    data[2] = channel->tx_sequence;

    if (CAN_Bench_QueueFrame(channel, &header, data) == HAL_OK)
    {
        ++stats->tx_queued;
        ++channel->tx_sequence;
    }
    else
    {
        ++stats->tx_queue_error;
    }
}

void CAN_Bench_Poll(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - last_tx_tick) >= BENCH_INTERVAL_MS / 2U)
    {
        last_tx_tick = now;
        CAN_Bench_PollChannel((send_can2_next == 0U) ? &can1 : &can2);
        send_can2_next ^= 1U;
    }
}

#if defined(ZDT42_MOTOR_TARGET)
void CAN_Bench_PollQueryComparison(void)
{
    static uint8_t send_query_next;
    uint32_t now = HAL_GetTick();

    if (can1_bench.start_step != BENCH_STARTED || (now - last_tx_tick) < BENCH_INTERVAL_MS / 2U)
    {
        return;
    }
    last_tx_tick = now;
    if (send_query_next == 0U)
    {
        CAN_Bench_PollChannel(&can1);
        send_query_next = 1U;
        return;
    }
    send_query_next = 0U;

    /* Use the same CAN1 configuration and mailbox as the proven 0x321 traffic. */
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0x43U, 0x7AU, 0x6BU};
    uint32_t mailbox;
    header.ExtId = 0x100U;
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 3U;
    header.TransmitGlobalTime = DISABLE;
    if (HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox) == HAL_OK)
    {
        ++can1_bench.tx_queued;
    }
    else
    {
        ++can1_bench.tx_queue_error;
    }
}
#endif

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CanBenchChannel *channel = CAN_Bench_Channel(hcan);
    volatile CanBenchStats *stats;
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t i;

    if (channel == NULL)
    {
        return;
    }
    stats = channel->stats;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
    {
        ++stats->rx_read_error;
        return;
    }

    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
        header.StdId != channel->rx_id)
    {
        return;
    }

    stats->rx_id = header.StdId;
    stats->rx_dlc = header.DLC;
    for (i = 0U; i < sizeof(data); ++i)
    {
        stats->rx_data[i] = (i < header.DLC) ? data[i] : 0U;
    }
    ++stats->rx_count;
}

static void CAN_Bench_OnTxComplete(CAN_HandleTypeDef *hcan)
{
    CanBenchChannel *channel = CAN_Bench_Channel(hcan);

    if (channel != NULL)
    {
        ++channel->stats->tx_done;
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CAN_Bench_OnTxComplete(hcan);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CAN_Bench_OnTxComplete(hcan);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    CAN_Bench_OnTxComplete(hcan);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    CanBenchChannel *channel = CAN_Bench_Channel(hcan);

    if (channel != NULL)
    {
        channel->stats->hal_error_bits |= HAL_CAN_GetError(hcan);
        ++channel->stats->error_count;
    }
}

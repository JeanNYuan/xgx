#include "zdt42_can.h"

/* ZDT X42S, Emm, fixed 0x6B checksum. Manual sections 4.2, 5.3 and 5.8.2. */
#define ZDT42_CHECK 0x6BU
#define ZDT42_READ_STATE 0x43U
#define ZDT42_SET_ENABLE 0xF3U
#define ZDT42_SET_SPEED 0xF6U
#define ZDT42_SET_POSITION 0xFDU
#define ZDT42_STOP_NOW 0xFEU
#define ZDT42_ACK 0x02U
#define ZDT42_POSITION_DONE 0x9FU
#define ZDT42_PAYLOAD_PER_FRAME 7U
#define ZDT42_STATE_SIZE 29U
#define ZDT42_POLL_MS 75U
#define ZDT42_QUERY_TEST_MS 500U
#define ZDT42_REPLY_MS 150U
#define ZDT42_OFFLINE_MS 1500U
#define ZDT42_DISABLE_RETRY_MS 500U
#define ZDT42_MAX_SPEED_UNITS 3000

typedef struct
{
    uint8_t address;
    uint8_t code;
    uint8_t size;
    uint8_t next_packet;
    uint32_t sent_ms;
    uint8_t data[ZDT42_STATE_SIZE];
} Zdt42Pending;

volatile Zdt42Status zdt42_status[ZDT42_MOTOR_COUNT];
volatile Zdt42Command zdt42_command = {1U, 15, 0, 10U, ZDT42_IDLE, ZDT42_RESULT_IDLE};
volatile Zdt42Bus zdt42_bus;

static CAN_HandleTypeDef *motor_can;
static Zdt42Pending pending;
static Zdt42Command queued[ZDT42_MOTOR_COUNT];
static uint8_t command_cursor;
volatile Zdt42Result zdt42_results[ZDT42_MOTOR_COUNT];
static uint32_t last_poll_ms;
static uint8_t poll_address = 1U;
static bool disable_latched;
static bool first_disable_pass;
static uint8_t disable_address;
static uint32_t disable_pass_ended_ms;
static uint32_t status_counts_at_disable[ZDT42_MOTOR_COUNT];

static uint16_t ReadU16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static uint32_t ReadU32(const uint8_t *data)
{
    return ((uint32_t)ReadU16(data) << 16) | ReadU16(&data[2]);
}

static float ReadAngle(const uint8_t *data)
{
    float angle = (float)ReadU32(&data[1]) * (360.0f / 65536.0f);
    return (data[0] == 0U) ? angle : -angle;
}

static uint32_t Magnitude(int32_t value)
{
    return (value < 0) ? 0U - (uint32_t)value : (uint32_t)value;
}

HAL_StatusTypeDef Zdt42_ConfigureCan(CAN_HandleTypeDef *hcan)
{
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    /* One sync TQ plus the two CubeMX segments, encoded as length minus one. */
    uint32_t bit_time_tq = 3U + (hcan->Init.TimeSeg1 >> CAN_BTR_TS1_Pos)
                              + (hcan->Init.TimeSeg2 >> CAN_BTR_TS2_Pos);
    uint32_t divider = ZDT42_CAN_BITRATE * bit_time_tq;

    zdt42_bus.pclk1_hz = pclk;
    zdt42_bus.bitrate = ZDT42_CAN_BITRATE;
    zdt42_bus.start_step = 1U;
    if (divider == 0U || (pclk % divider) != 0U || pclk / divider == 0U || pclk / divider > 1024U)
    {
        zdt42_bus.start_status = HAL_ERROR;
        return HAL_ERROR;
    }
    hcan->Init.Prescaler = pclk / divider;
    if (ZDT42_QUERY_TX_ONLY != ZDT42_QUERY_COMPARE)
    {
        hcan->Init.Mode = CAN_MODE_NORMAL;
        hcan->Init.SyncJumpWidth = CAN_SJW_1TQ;
        hcan->Init.AutoBusOff = ENABLE;
        hcan->Init.AutoRetransmission = DISABLE;
        hcan->Init.ReceiveFifoLocked = ENABLE;
        hcan->Init.TransmitFifoPriority = ENABLE;
    }
    zdt42_bus.start_status = HAL_OK;
    return HAL_OK;
}

void Zdt42_Start(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};

    motor_can = hcan;
    zdt42_bus.btr = hcan->Instance->BTR;
    zdt42_bus.msr = hcan->Instance->MSR;

    if (ZDT42_QUERY_TX_ONLY == 0)
    {
        zdt42_bus.start_step = 2U;
        filter.FilterMaskIdHigh = 0xFFFFU;
        filter.FilterMaskIdLow = 0xF806U; /* Match address, IDE and RTR, allow the packet byte. */
        filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
        filter.FilterMode = CAN_FILTERMODE_IDMASK;
        filter.FilterScale = CAN_FILTERSCALE_32BIT;
        filter.FilterActivation = CAN_FILTER_ENABLE;
        filter.SlaveStartFilterBank = 14U;
        for (uint32_t address = 1U; address <= ZDT42_MOTOR_COUNT; ++address)
        {
            filter.FilterBank = address - 1U;
            filter.FilterIdLow = (address << 11) | CAN_ID_EXT;
            zdt42_bus.start_status = HAL_CAN_ConfigFilter(hcan, &filter);
            if (zdt42_bus.start_status != HAL_OK)
            {
                return;
            }
        }
    }

    zdt42_bus.start_step = 3U;
    zdt42_bus.start_status = HAL_CAN_Start(hcan);
    zdt42_bus.msr = hcan->Instance->MSR;
    if (zdt42_bus.start_status == HAL_OK)
    {
        zdt42_bus.start_step = 4U;
    }
}

static bool QueueFrames(uint8_t address, uint8_t code, const uint8_t *payload, uint8_t size)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t queued_mailboxes = 0U;
    uint32_t slots = (size + ZDT42_PAYLOAD_PER_FRAME - 1U) / ZDT42_PAYLOAD_PER_FRAME;
    uint8_t offset = 0U;

    if (HAL_CAN_GetTxMailboxesFreeLevel(motor_can) < slots)
    {
        ++zdt42_bus.tx_errors;
        return false;
    }
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.TransmitGlobalTime = DISABLE;
    for (uint32_t packet = 0U; packet < slots; ++packet)
    {
        uint8_t data[8] = {code};
        uint8_t count = (uint8_t)(size - offset);
        uint32_t mailbox;
        if (count > ZDT42_PAYLOAD_PER_FRAME)
        {
            count = ZDT42_PAYLOAD_PER_FRAME;
        }
        for (uint8_t i = 0U; i < count; ++i)
        {
            data[i + 1U] = payload[offset + i];
        }
        header.ExtId = ((uint32_t)address << 8) | packet;
        header.DLC = count + 1U;
        if (HAL_CAN_AddTxMessage(motor_can, &header, data, &mailbox) != HAL_OK)
        {
            if (queued_mailboxes != 0U)
            {
                (void)HAL_CAN_AbortTxRequest(motor_can, queued_mailboxes);
            }
            ++zdt42_bus.tx_errors;
            return false;
        }
        queued_mailboxes |= mailbox;
        offset = (uint8_t)(offset + count);
        ++zdt42_bus.tx_frames;
    }
    return true;
}

static bool Send(uint8_t address, uint8_t code, const uint8_t *payload, uint8_t size, uint32_t now)
{
    if (!QueueFrames(address, code, payload, size))
    {
        return false;
    }
    if (ZDT42_QUERY_TX_ONLY == 0)
    {
        pending.address = address;
        pending.code = code;
        pending.sent_ms = now;
        pending.size = 0U;
        pending.next_packet = 0U;
    }
    return true;
}

static void SendStatusQuery(uint8_t address, uint32_t now)
{
    const uint8_t request[] = {0x7AU, ZDT42_CHECK};
    if (Send(address, ZDT42_READ_STATE, request, sizeof(request), now))
    {
        zdt42_bus.last_query_id = (uint32_t)address << 8;
    }
    last_poll_ms = now;
}

static void PollTxStatus(CAN_TypeDef *can)
{
    uint32_t esr = can->ESR;
    uint32_t lec = (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos;
    uint32_t tsr = can->TSR;
    uint32_t completed = tsr & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2);

    zdt42_bus.esr = esr;
    if (lec > 0U && lec < 7U)
    {
        zdt42_bus.last_error_lec = lec;
    }
    if (completed == 0U)
    {
        return;
    }
    /* W1C releases the completion flags, leaving other mailboxes alone. */
    can->TSR = completed;
    for (uint32_t i = 0U; i < 3U; ++i)
    {
        uint32_t flags = tsr >> (8U * i);
        if ((flags & CAN_TSR_RQCP0) == 0U)
        {
            continue;
        }
        if ((flags & CAN_TSR_TXOK0) != 0U)
        {
            ++zdt42_bus.tx_ok;
        }
        else
        {
            ++zdt42_bus.tx_failed;
        }
    }
}

static void ReceiveState(volatile Zdt42Status *status, uint8_t packet, const uint8_t *data,
                         uint8_t count, uint32_t now)
{
    if (packet != pending.next_packet || pending.size + count > ZDT42_STATE_SIZE ||
        (pending.size + count < ZDT42_STATE_SIZE && count != ZDT42_PAYLOAD_PER_FRAME))
    {
        ++zdt42_bus.bad_replies;
        pending.size = 0U;
        pending.next_packet = 0U;
        return;
    }
    for (uint8_t i = 0U; i < count; ++i)
    {
        pending.data[pending.size + i] = data[i];
    }
    pending.size = (uint8_t)(pending.size + count);
    ++pending.next_packet;

    if (pending.size == ZDT42_STATE_SIZE)
    {
        const uint8_t *state = pending.data;
        pending.address = 0U;
        if (state[0] != 0x1FU || state[1] != 0x09U || state[28] != ZDT42_CHECK ||
            state[8] > 1U || state[13] > 1U || state[16] > 1U || state[21] > 1U)
        {
            ++zdt42_bus.bad_replies;
            return;
        }
        status->bus_mv = ReadU16(&state[2]);
        status->phase_ma = ReadU16(&state[4]);
        status->encoder = ReadU16(&state[6]);
        status->target_deg = ReadAngle(&state[8]);
        status->speed_rpm = (state[13] == 0U) ? (int32_t)ReadU16(&state[14]) : -(int32_t)ReadU16(&state[14]);
        status->position_deg = ReadAngle(&state[16]);
        status->error_deg = ReadAngle(&state[21]);
        status->home_flags = state[26];
        status->motor_flags = state[27];
        status->updated_ms = now;
        status->online = 1U;
        ++status->received;
    }
}

static void Receive(const CAN_RxHeaderTypeDef *header, const uint8_t *data, uint32_t now)
{
    uint32_t address = header->ExtId >> 8;
    uint8_t packet = (uint8_t)header->ExtId;
    uint8_t code = data[0];

    if (header->IDE != CAN_ID_EXT || header->RTR != CAN_RTR_DATA || header->DLC < 2U ||
        header->DLC > 8U || address < 1U || address > ZDT42_MOTOR_COUNT)
    {
        return;
    }
    volatile Zdt42Status *status = &zdt42_status[address - 1U];
    if (header->DLC == 3U && packet == 0U && data[2] == ZDT42_CHECK)
    {
        if (code == ZDT42_SET_POSITION && data[1] == ZDT42_POSITION_DONE)
        {
            ++status->position_done_count;
        }
        if (address == pending.address && code == pending.code &&
            (data[1] == ZDT42_ACK || data[1] == 0xE2U || data[1] == 0xEEU))
        {
            status->last_reply_code = code;
            status->last_reply_status = data[1];
            pending.address = 0U;
            if (code != ZDT42_READ_STATE)
            {
                zdt42_command.result = (data[1] == ZDT42_ACK) ? ZDT42_RESULT_ACK : ZDT42_RESULT_REJECTED;
                zdt42_results[address - 1U] = zdt42_command.result;
            }
            else if (data[1] != ZDT42_ACK)
            {
                ++zdt42_bus.bad_replies;
            }
        }
        return;
    }
    if (address == pending.address && code == ZDT42_READ_STATE && code == pending.code)
    {
        ReceiveState(status, packet, &data[1], (uint8_t)(header->DLC - 1U), now);
    }
}

static Zdt42Result Submit(Zdt42Action action, uint32_t now)
{
    uint32_t address = zdt42_command.address;
    int32_t speed = zdt42_command.speed_units;
    int32_t pulses = zdt42_command.relative_pulses;
    uint32_t acceleration = zdt42_command.acceleration;
    uint8_t code;
    uint8_t size;
    uint8_t payload[11] = {0};

    if (address < 1U || address > ZDT42_MOTOR_COUNT)
    {
        return ZDT42_RESULT_BAD_ARGUMENT;
    }
    volatile Zdt42Status *status = &zdt42_status[address - 1U];
    switch (action)
    {
        case ZDT42_ENABLE:
        case ZDT42_DISABLE:
            code = ZDT42_SET_ENABLE;
            payload[0] = 0xABU;
            payload[1] = (action == ZDT42_ENABLE) ? 1U : 0U;
            size = 4U;
            break;
        case ZDT42_STOP:
            code = ZDT42_STOP_NOW;
            payload[0] = 0x98U;
            size = 3U;
            break;
        case ZDT42_SPEED:
        case ZDT42_MOVE_RELATIVE:
        case ZDT42_MOVE_ABSOLUTE:
        case ZDT42_MOVE_INCREMENT:
        {
            bool position = action == ZDT42_MOVE_RELATIVE || action == ZDT42_MOVE_ABSOLUTE || action == ZDT42_MOVE_INCREMENT;
            if (speed < -ZDT42_MAX_SPEED_UNITS || speed > ZDT42_MAX_SPEED_UNITS ||
                acceleration > 255U || (position && (speed <= 0 || (action != ZDT42_MOVE_ABSOLUTE && pulses == 0))))
            {
                return ZDT42_RESULT_BAD_ARGUMENT;
            }
            if (status->online == 0U)
            {
                return ZDT42_RESULT_NO_STATUS;
            }
            if ((status->motor_flags & (ZDT42_MOTOR_ENABLED | ZDT42_MOTOR_STALL_FLAGS)) != ZDT42_MOTOR_ENABLED)
            {
                return ZDT42_RESULT_NOT_READY;
            }
            uint32_t rpm = Magnitude(speed);
            payload[0] = ((position ? pulses : speed) < 0) ? 1U : 0U;
            payload[1] = (uint8_t)(rpm >> 8);
            payload[2] = (uint8_t)rpm;
            payload[3] = (uint8_t)acceleration;
            code = ZDT42_SET_SPEED;
            size = 6U;
            if (position)
            {
                uint32_t steps = Magnitude(pulses);
                payload[4] = (uint8_t)(steps >> 24);
                payload[5] = (uint8_t)(steps >> 16);
                payload[6] = (uint8_t)(steps >> 8);
                payload[7] = (uint8_t)steps;
                /* Keep all three semantics explicit. Older Emm drivers use
                   mode 0/1 only; mode 2 can be interpreted as absolute there. */
                payload[8] = action == ZDT42_MOVE_INCREMENT ? 0U :
                             action == ZDT42_MOVE_ABSOLUTE ? 1U : 2U;
                code = ZDT42_SET_POSITION;
                size = 11U;
            }
            break;
        }
        default:
            return ZDT42_RESULT_BAD_ARGUMENT;
    }
    payload[size - 1U] = ZDT42_CHECK;
    return Send((uint8_t)address, code, payload, size, now) ? ZDT42_RESULT_SENT : ZDT42_RESULT_TX_ERROR;
}

bool Zdt42_Request(Zdt42Action action, uint8_t address, int32_t speed_units,
                   int32_t relative_pulses, uint8_t acceleration)
{
    if (ZDT42_QUERY_TX_ONLY != 0 || disable_latched || zdt42_bus.start_step != 4U ||
        action < ZDT42_ENABLE || action > ZDT42_MOVE_INCREMENT ||
        address < 1U || address > ZDT42_MOTOR_COUNT ||
        speed_units < -ZDT42_MAX_SPEED_UNITS || speed_units > ZDT42_MAX_SPEED_UNITS)
    {
        return false;
    }
    if ((action == ZDT42_MOVE_RELATIVE || action == ZDT42_MOVE_ABSOLUTE || action == ZDT42_MOVE_INCREMENT) &&
        (speed_units <= 0 || (action != ZDT42_MOVE_ABSOLUTE && relative_pulses == 0)))
    {
        return false;
    }
    Zdt42Command *slot = &queued[address - 1U];
    if (slot->request != ZDT42_IDLE && action != ZDT42_STOP &&
        action != ZDT42_DISABLE && !(action == ZDT42_SPEED && slot->request == ZDT42_SPEED))
    {
        return false;
    }
    slot->address = address;
    slot->speed_units = speed_units;
    slot->relative_pulses = relative_pulses;
    slot->acceleration = acceleration;
    slot->request = action;
    zdt42_results[address - 1U] = ZDT42_RESULT_IDLE;
    return true;
}

void Zdt42_LatchDisable(void)
{
    if (ZDT42_QUERY_TX_ONLY != 0 || disable_latched)
    {
        return;
    }

    disable_latched = true;
    first_disable_pass = true;
    disable_address = 1U;
    for (uint8_t i = 0U; i < ZDT42_MOTOR_COUNT; ++i)
    {
        status_counts_at_disable[i] = zdt42_status[i].received;
        queued[i].request = ZDT42_IDLE;
    }

    zdt42_command.request = ZDT42_IDLE;
    zdt42_command.result = ZDT42_RESULT_IDLE;
    pending.address = 0U;
    if (zdt42_bus.start_step == 4U)
    {
        (void)HAL_CAN_AbortTxRequest(motor_can, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
}

static bool ServiceDisablePass(uint32_t now)
{
    if (disable_address > ZDT42_MOTOR_COUNT)
    {
        if (now - disable_pass_ended_ms < ZDT42_DISABLE_RETRY_MS)
        {
            return false;
        }
        first_disable_pass = false;
        disable_address = 1U;
    }

    uint8_t index = disable_address - 1U;
    const volatile Zdt42Status *status = &zdt42_status[index];
    bool confirmed = status->online != 0U && status->received != status_counts_at_disable[index] &&
                     (status->motor_flags & ZDT42_MOTOR_ENABLED) == 0U;
    if (first_disable_pass || !confirmed)
    {
        if (HAL_CAN_GetTxMailboxesFreeLevel(motor_can) == 0U)
        {
            return true;
        }
        /* A missing ACK from one address must not delay disabling the others. */
        const uint8_t payload[] = {0xABU, 0U, 0U, ZDT42_CHECK};
        (void)QueueFrames(disable_address, ZDT42_SET_ENABLE, payload, sizeof(payload));
    }
    if (++disable_address > ZDT42_MOTOR_COUNT)
    {
        disable_pass_ended_ms = now;
    }
    return true;
}

/* ---------------------------------------------------------------------------
   ISR-safe immediate stop.

   The normal path (Zdt42_Request -> Zdt42_Poll -> Submit) is a cooperative
   one-slot queue: a request is refused while another is in flight, and frames
   only leave on the next Poll(). Neither is acceptable for a panic button.

   So this writes the FE 98 00 6B frame straight into the CAN transmit
   mailboxes with plain register accesses -- no HAL locks, no state machine, no
   scheduler bookkeeping, therefore safe to call from an interrupt handler.

   Timing: a 4-byte extended frame at 1 Mbps occupies the bus ~130 us, and there
   are 3 mailboxes, so four motors go out back-to-back within roughly 0.2 ms.
   The mailbox wait below is bounded; if the bus is wedged it gives up instead
   of hanging inside the ISR. */
bool Zdt42_StopAllFast(void)
{
    CAN_TypeDef *can;
    bool all_queued = true;

    if (motor_can == 0 || zdt42_bus.start_step != 4U)
    {
        return false;
    }
    can = motor_can->Instance;

    /* First kill anything already waiting in the mailboxes. Otherwise a speed
       frame queued a microsecond earlier could win arbitration and be sent AFTER
       the stop -- the car would keep rolling. Aborting is a W1C on the ABRQ bits,
       and a frame that already started on the wire simply finishes first (it is
       a few hundred microseconds; nothing better is possible). */
    can->TSR = (CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2);

    for (uint8_t address = 1U; address <= ZDT42_CHASSIS_COUNT; ++address)
    {
        queued[address - 1U].request = ZDT42_IDLE;
        uint32_t mailbox = 0xFFFFFFFFU;

        /* Bounded wait for a free mailbox. ~20k iterations is well under a
           millisecond at 168 MHz and stops the ISR hanging on a dead bus. */
        for (uint32_t spin = 0U; spin < 20000U && mailbox == 0xFFFFFFFFU; ++spin)
        {
            uint32_t tsr = can->TSR;
            for (uint32_t i = 0U; i < 3U; ++i)
            {
                if ((tsr & (CAN_TSR_TME0 << (8U * i))) != 0U)
                {
                    mailbox = i;
                    break;
                }
            }
        }
        if (mailbox == 0xFFFFFFFFU)
        {
            all_queued = false;
            continue;
        }

        /* Identifier: extended, (address << 8) | packet 0. */
        can->sTxMailBox[mailbox].TIR = ((((uint32_t)address << 8) << CAN_TI0R_EXID_Pos) |
                                        CAN_TI0R_IDE);
        /* Four data bytes: FE 98 00 6B. */
        can->sTxMailBox[mailbox].TDTR = 4U;
        can->sTxMailBox[mailbox].TDLR = (uint32_t)ZDT42_STOP_NOW |
                                        ((uint32_t)0x98U << 8) |
                                        ((uint32_t)0x00U << 16) |
                                        ((uint32_t)ZDT42_CHECK << 24);
        can->sTxMailBox[mailbox].TDHR = 0U;
        /* Raise TXRQ last: the frame is complete only at this instant. */
        can->sTxMailBox[mailbox].TIR |= CAN_TI0R_TXRQ;
        ++zdt42_bus.tx_frames;
    }

    /* The scheduler's view is now stale -- drop the pending slot so the next
       Poll() starts clean instead of waiting 150 ms for a reply that is gone. */
    pending.address = 0U;
    pending.size = 0U;
    pending.next_packet = 0U;
    zdt42_command.request = ZDT42_IDLE;

    return all_queued;
}

void Zdt42_Poll(void)
{
    if (zdt42_bus.start_step != 4U)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    if (zdt42_command.request != ZDT42_IDLE)
    {
        Zdt42Action requested = zdt42_command.request;
        zdt42_command.request = ZDT42_IDLE;
        if (!Zdt42_Request(requested, (uint8_t)zdt42_command.address,
                           zdt42_command.speed_units, zdt42_command.relative_pulses,
                           (uint8_t)zdt42_command.acceleration))
        {
            zdt42_command.result = ZDT42_RESULT_BAD_ARGUMENT;
        }
    }
    PollTxStatus(motor_can->Instance);
    if (ZDT42_QUERY_TX_ONLY != 0)
    {
        if ((now - last_poll_ms) >= ZDT42_QUERY_TEST_MS)
        {
            SendStatusQuery(1U, now);
        }
        return;
    }
    for (uint8_t i = 0U; i < 8U && HAL_CAN_GetRxFifoFillLevel(motor_can, CAN_RX_FIFO0) != 0U; ++i)
    {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8] = {0};
        if (HAL_CAN_GetRxMessage(motor_can, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        Receive(&header, data, now);
    }
    if (pending.address != 0U && (now - pending.sent_ms) >= ZDT42_REPLY_MS)
    {
        ++zdt42_status[pending.address - 1U].timeouts;
        if (pending.code != ZDT42_READ_STATE)
        {
            zdt42_command.result = ZDT42_RESULT_TIMEOUT;
            zdt42_results[pending.address - 1U] = ZDT42_RESULT_TIMEOUT;
        }
        pending.address = 0U;
    }
    for (uint8_t i = 0U; i < ZDT42_MOTOR_COUNT; ++i)
    {
        if (now - zdt42_status[i].updated_ms >= ZDT42_OFFLINE_MS)
        {
            zdt42_status[i].online = 0U;
        }
    }
    if (disable_latched)
    {
        if (ServiceDisablePass(now))
        {
            return;
        }
    }
    else
    {
        if (pending.address == 0U && now - last_poll_ms >= ZDT42_POLL_MS)
        {
            SendStatusQuery(poll_address, now);
            poll_address = (poll_address >= ZDT42_MOTOR_COUNT) ? 1U : (uint8_t)(poll_address + 1U);
            return;
        }
        /* Round robin gives every address a slot. Queries retain their pending
           reassembly until complete. STOP/DISABLE can preempt an in-flight query. */
        for (uint8_t i = 0U; i < ZDT42_MOTOR_COUNT; ++i)
        {
            uint8_t index = (uint8_t)((command_cursor + i) % ZDT42_MOTOR_COUNT);
            Zdt42Action action = queued[index].request;
            if (action == ZDT42_IDLE ||
                (pending.address != 0U && action != ZDT42_STOP && action != ZDT42_DISABLE))
            {
                continue;
            }
            zdt42_command = queued[index];
            queued[index].request = ZDT42_IDLE;
            command_cursor = (uint8_t)((index + 1U) % ZDT42_MOTOR_COUNT);
            zdt42_command.request = ZDT42_IDLE;
            zdt42_command.result = Submit(action, now);
            zdt42_results[index] = zdt42_command.result;
            return;
        }
    }
    if (pending.address == 0U && (now - last_poll_ms) >= ZDT42_POLL_MS)
    {
        SendStatusQuery(poll_address, now);
        poll_address = (poll_address >= ZDT42_MOTOR_COUNT) ? 1U : (uint8_t)(poll_address + 1U);
    }
}

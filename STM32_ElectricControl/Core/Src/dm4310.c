#include "dm4310.h"
#include <math.h>
#include <string.h>

volatile Dm4310Status dm4310;
volatile DmWorldConfig dm_world = {-3.14f, 180.0f, 1.0f, 1U, 1U};
static CAN_HandleTypeDef *bus;
static bool streaming, disable_latched, disable_pending;
static uint32_t last_tx_ms;
static uint32_t last_status_ms;
static uint32_t zero_baseline;
static void CancelStream(void)
{
    bool was_streaming = streaming;
    streaming = false;
    if (was_streaming && bus)
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}
static uint32_t special_id = DM4310_SPECIAL_ID;
bool Dm4310_SetSpecialId(uint32_t id)
{
    if (streaming || disable_pending || dm4310.zero_state == 1U ||
        (id != DM4310_CAN_ID && id != 0x100U + DM4310_CAN_ID))
        return false;
    special_id = id;
    return true;
}
uint32_t Dm4310_GetSpecialId(void)
{
    return special_id;
}
static float target_position, target_velocity;

static bool Send(uint32_t id, const uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    if (!bus || dm4310.start_status != HAL_OK || HAL_CAN_GetTxMailboxesFreeLevel(bus) == 0U ||
        HAL_CAN_AddTxMessage(bus, &header, (uint8_t *)data, &mailbox) != HAL_OK)
    {
        ++dm4310.tx_errors;
        return false;
    }
    ++dm4310.tx_frames;
    return true;
}

static bool Special(uint8_t code)
{
    uint8_t data[8];
    memset(data, 0xFF, sizeof(data));
    data[7] = code;
    return Send(special_id, data);
}


/* Cable-safe continuous coordinate route. No modulo/shortest-angle remapping. */
#define DM_ROUTE_LOOKAHEAD_RAD 0.15f
#define DM_ROUTE_DEVIATION_RAD 0.12f
static float route_start, route_best, route_previous;
static int route_direction;
static uint32_t route_previous_ms;
static void SafetyTrip(uint32_t reason)
{
    if (!dm4310.safety_fault)
    {
        dm4310.safety_fault = reason;
        ++dm4310.safety_count;
        dm4310.safety_position_rad = dm4310.position_rad;
        dm4310.safety_target_rad = target_position;
    }
    CancelStream();
    disable_pending = true;
    if (bus)
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    (void)Special(0xFDU); /* Immediate disable, then Poll retries until confirmed. */
    last_tx_ms = HAL_GetTick();
}
static void SafetyObserve(void)
{
    float q = dm4310.position_rad;
    uint32_t now = HAL_GetTick();
    if (dm4310.state == 1U && (!isfinite(q) || q <= DM4310_MIN_RAD))
    {
        SafetyTrip(1U);
        return;
    }
    if (!streaming)
        return;
    if (dm4310.state != 1U)
    {
        SafetyTrip(6U);
        return;
    }
    if (now - route_previous_ms <= 100U && fabsf(q - route_previous) > 0.7f)
    {
        SafetyTrip(5U); /* Wrapped/jumping coordinates cannot safely steer cables. */
        return;
    }
    route_previous = q;
    route_previous_ms = now;
    float low = fminf(route_start, target_position) - DM_ROUTE_DEVIATION_RAD;
    float high = fmaxf(route_start, target_position) + DM_ROUTE_DEVIATION_RAD;
    if (q < low || q > high)
    {
        SafetyTrip(3U);
        return;
    }
    if ((route_direction > 0 && q < route_best - DM_ROUTE_DEVIATION_RAD) ||
        (route_direction < 0 && q > route_best + DM_ROUTE_DEVIATION_RAD))
    {
        SafetyTrip(2U);
        return;
    }
    if (route_direction > 0) route_best = fmaxf(route_best, q);
    if (route_direction < 0) route_best = fminf(route_best, q);
}

HAL_StatusTypeDef Dm4310_Init(CAN_HandleTypeDef *can)
{
    bus = can;
    dm4310.safety_fault = dm4310.safety_count = 0U;
    dm4310.safety_position_rad = dm4310.safety_target_rad = 0.0f;
    dm4310.start_status = HAL_ERROR;
    streaming = false;
    disable_latched = false;
    disable_pending = false;
    last_status_ms = HAL_GetTick();
    dm4310.zero_state = dm4310.zero_count = dm4310.zero_requests = dm4310.zero_sent_ms =
        zero_baseline = 0U;
    CAN_FilterTypeDef filter = {0};
    /* Bank 14 belongs to CAN2; banks 0..5 belong to the six Emm devices.
       Learn the host feedback ID since the actual MST_ID is user-configured. */
    filter.FilterBank = 14U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterMaskIdLow = 6U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14U;
    uint32_t tq =
        3U + (can->Init.TimeSeg1 >> CAN_BTR_TS1_Pos) + (can->Init.TimeSeg2 >> CAN_BTR_TS2_Pos);
    uint32_t divider = DM4310_BITRATE * tq;
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    if (!divider || pclk % divider || pclk / divider > 1024U || pclk / divider == 0U)
    {
        return HAL_ERROR;
    }
    can->Init.Prescaler = pclk / divider;
    can->Init.AutoBusOff = ENABLE;
    can->Init.AutoRetransmission = DISABLE;
    if (HAL_CAN_Init(can) != HAL_OK || HAL_CAN_ConfigFilter(can, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
    dm4310.start_status = HAL_CAN_Start(can);
    return dm4310.start_status;
}

bool Dm4310_Enable(void)
{
    if (dm4310.online && dm4310.position_rad <= DM4310_MIN_RAD)
    {
        SafetyTrip(1U);
        return false;
    }

    if (disable_latched || dm4310.safety_fault || disable_pending || dm4310.zero_state == 1U)
    {
        return false;
    }
    return Special(0xFCU);
}

static bool SetTarget(float position, float velocity)
{
    uint32_t now = HAL_GetTick();
    if (disable_latched || dm4310.safety_fault || disable_pending || dm4310.zero_state == 1U || !bus ||
        dm4310.start_status != HAL_OK || !dm4310.online || now - dm4310.updated_ms >= 500U ||
        dm4310.state != 1U || !isfinite(position) || !isfinite(velocity) ||
        fabsf(position) > 12.5f || velocity <= 0.0f)
        return false;
    if (streaming && position == target_position && velocity == target_velocity)
        return true;
    if (streaming)
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    target_position = position;
    target_velocity = velocity;
    route_start = route_best = route_previous = dm4310.position_rad;
    route_previous_ms = now;
    route_direction = position > route_start + 0.02f ? 1 : position < route_start - 0.02f ? -1 : 0;
    streaming = true;
    last_tx_ms = now - 20U;
    return true;
}

bool Dm4310_SetPosition(float position, float velocity)
{
    return Dm4310_PositionAllowed(position) && SetTarget(position, velocity);
}

float Dm4310_WorldDegrees(float q)
{
    float a = fmodf(dm_world.reference_deg +
                        (q - dm_world.reference_rad) * dm_world.direction * 57.29577951308232f,
                    360.0f);
    return a < 0.0f ? a + 360.0f : a;
}
bool Dm4310_WorldToPosition(float degrees, float *out)
{
    if (!out || !isfinite(degrees) || !dm_world.valid)
        return false;
    float delta = fmodf(degrees - dm_world.reference_deg, 360.0f) * 0.0174532925199433f;
    for (int k = -4; k <= 4; k++)
    {
        float q =
            dm_world.reference_rad + dm_world.direction * (delta + (float)k * 6.283185307179586f);
        if (q >= DM4310_MIN_RAD - 0.00001f && q <= DM4310_MAX_RAD + 0.00001f)
        {
            *out = fminf(DM4310_MAX_RAD, fmaxf(DM4310_MIN_RAD, q));
            return true;
        }
    }
    return false;
}
bool Dm4310_SetWorldPosition(float degrees, float speed)
{
    float q;
    return Dm4310_WorldToPosition(degrees, &q) && Dm4310_SetPosition(q, speed);
}
int32_t Dm4310_SetWorldConfig(float q, float angle, float direction)
{
    if (disable_latched || dm4310.safety_fault)
        return -3;
    if (!isfinite(q) || fabsf(q) > 12.5f || !isfinite(angle) ||
        (direction != 1.0f && direction != -1.0f))
        return -1;
    if (dm4310.zero_state == 1U)
        return -14;
    if (!dm4310.online || HAL_GetTick() - dm4310.updated_ms >= 500U)
        return -4;
    if (dm4310.state != 0U || disable_pending)
        return -12;
    if (fabsf(dm4310.velocity_rad_s) >= 0.1f)
        return -13;
    dm_world.reference_rad = q;
    dm_world.reference_deg = fmodf(angle, 360.0f);
    dm_world.direction = direction;
    ++dm_world.revision;
    dm_world.valid = 1U;
    return 1;
}

bool Dm4310_Hold(void)
{
    return SetTarget(dm4310.position_rad, 0.3f);
}

bool Dm4310_Disable(void)
{
    CancelStream();
    disable_pending = true;
    if (bus)
    {
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
    return true;
}

int32_t Dm4310_SetZero(void)
{
    uint32_t now = HAL_GetTick();
    if (disable_latched || dm4310.safety_fault)
        return -3;
    if (!bus || dm4310.start_status != HAL_OK || !dm4310.online || now - dm4310.updated_ms >= 500U)
        return -4;
    if (dm4310.zero_state == 1U)
        return -14;
    if (dm4310.state != 0U || disable_pending)
        return -12;
    if (!isfinite(dm4310.velocity_rad_s) || fabsf(dm4310.velocity_rad_s) > 0.1f)
        return -13;
    CancelStream();
    target_position = 0.0f;
    target_velocity = 0.0f;
    (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    if (!Special(0xFEU))
        return -4;
    dm_world.valid = 0U;
    ++dm_world.revision;
    zero_baseline = dm4310.received;
    dm4310.zero_sent_ms = now;
    dm4310.zero_state = 1U;
    ++dm4310.zero_requests;
    last_tx_ms = now;
    last_status_ms = now - 100U;
    return 1;
}

void Dm4310_LatchDisable(void)
{
    disable_latched = true;
    if (dm4310.zero_state == 1U)
        dm4310.zero_state = 4U;
    CancelStream();
    disable_pending = true;
    if (bus)
    {
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
}

void Dm4310_Poll(void)
{
    if (!bus || dm4310.start_status != HAL_OK)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < 8U && HAL_CAN_GetRxFifoFillLevel(bus, CAN_RX_FIFO0); ++i)
    {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(bus, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != 8U ||
            (data[0] & 0x0FU) != DM4310_CAN_ID ||
            (dm4310.received != 0U && header.StdId != dm4310.feedback_id))
        {
            continue;
        }
        uint32_t p = ((uint32_t)data[1] << 8) | data[2];
        uint32_t v = ((uint32_t)data[3] << 4) | (data[4] >> 4);
        uint32_t t = ((uint32_t)(data[4] & 15U) << 8) | data[5];
        dm4310.feedback_id = header.StdId;
        dm4310.state = data[0] >> 4;
        dm4310.position_rad = (float)p * 25.0f / 65535.0f - 12.5f;
        dm4310.velocity_rad_s = (float)v * 60.0f / 4095.0f - 30.0f;
        dm4310.torque_nm = (float)t * 20.0f / 4095.0f - 10.0f;
        dm4310.mos_temperature = data[6];
        dm4310.rotor_temperature = data[7];
        dm4310.updated_ms = now;
        dm4310.online = 1U;
        ++dm4310.received;
        SafetyObserve();
        if (dm4310.state != 1U)
        {
            CancelStream();
        }
    }
    if (streaming && now - dm4310.updated_ms >= 150U)
        SafetyTrip(4U);
    if (now - dm4310.updated_ms >= 500U)
    {
        dm4310.online = 0U;
        CancelStream();
    }
    if (dm4310.zero_state == 1U)
    {
        if (dm4310.received != zero_baseline && dm4310.online && dm4310.state == 0U &&
            fabsf(dm4310.position_rad) < 0.02f && fabsf(dm4310.velocity_rad_s) < 0.1f)
        {
            dm4310.zero_state = 2U;
            ++dm4310.zero_count;
        }
        else if (now - dm4310.zero_sent_ms >= 1500U)
            dm4310.zero_state = 3U;
    }
    if (disable_pending && now - last_tx_ms >= 20U)
    {
        last_tx_ms = now;
        /* Keep retrying until feedback confirms disabled. */
        if (Special(0xFDU) && dm4310.online && dm4310.state == 0U)
        {
            disable_pending = false;
        }
    }
    else if (streaming && now - last_tx_ms >= 20U)
    {
        uint8_t data[8];
        /* Small same-direction waypoints prevent shortest-path full turns.
           Velocity remains the requested POS_VEL limit; no acceleration ramp. */
        float delta = target_position - dm4310.position_rad;
        float commanded_position = dm4310.position_rad +
            fminf(DM_ROUTE_LOOKAHEAD_RAD, fmaxf(-DM_ROUTE_LOOKAHEAD_RAD, delta));
        memcpy(data, &commanded_position, 4U);
        memcpy(data + 4, &target_velocity, 4U);
        last_tx_ms = now;
        (void)Send(0x100U + DM4310_CAN_ID, data);
    }
    /* DM firmware is request/reply: one enable reply alone cannot keep online
       status fresh while the user edits a target. Read status without motion. */
    if (!streaming && now - last_status_ms >= 100U)
    {
        const uint8_t query[8] = {DM4310_CAN_ID & 0xFFU, DM4310_CAN_ID >> 8, 0xCCU, 0, 0, 0, 0, 0};
        last_status_ms = now;
        (void)Send(0x7FFU, query);
    }
}

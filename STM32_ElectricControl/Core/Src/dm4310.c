#include "dm4310.h"
#include "dm_trajectory.h"
#include <math.h>
#include <string.h>

volatile Dm4310Status dm4310;
static CAN_HandleTypeDef *bus;
static bool streaming, disable_latched, disable_pending;
static uint32_t last_tx_ms;
static uint32_t last_status_ms;
static uint32_t zero_baseline, profile_ms;
static DmTrajectory trajectory;
static void CancelProfile(uint32_t state)
{
    bool was_streaming = streaming;
    streaming = false;
    if (was_streaming && bus) (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    dm4310.motion_state = state;
    dm4310.command_velocity_rad_s = 0.0f;
    dm4310.remaining_s = 0.0f;
}
static uint32_t special_id = DM4310_SPECIAL_ID;
bool Dm4310_SetSpecialId(uint32_t id)
{
    if (streaming || disable_pending || dm4310.zero_state==1U || (id != DM4310_CAN_ID && id != 0x100U + DM4310_CAN_ID)) return false;
    special_id = id;
    return true;
}
uint32_t Dm4310_GetSpecialId(void) { return special_id; }
static float target_position, target_velocity;

static bool Send(uint32_t id, const uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    if (!bus || dm4310.start_status != HAL_OK ||
        HAL_CAN_GetTxMailboxesFreeLevel(bus) == 0U ||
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

HAL_StatusTypeDef Dm4310_Init(CAN_HandleTypeDef *can)
{
    bus = can;
    dm4310.start_status = HAL_ERROR;
    streaming = false;
    disable_latched = false;
    disable_pending = false;
    last_status_ms = HAL_GetTick();
    profile_ms = last_status_ms;
    memset(&trajectory, 0, sizeof(trajectory));
    dm4310.acceleration_rad_s2 = 2.0f; dm4310.motion_revision = 1U;
    dm4310.motion_state = 0U;
    dm4310.command_position_rad = dm4310.command_velocity_rad_s = 0.0f;
    dm4310.goal_rad = dm4310.velocity_limit_rad_s = dm4310.remaining_s = 0.0f;
    dm4310.zero_state=dm4310.zero_count=dm4310.zero_requests=dm4310.zero_sent_ms=zero_baseline=0U;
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
    uint32_t tq = 3U + (can->Init.TimeSeg1 >> CAN_BTR_TS1_Pos) +
                       (can->Init.TimeSeg2 >> CAN_BTR_TS2_Pos);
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
    if (disable_latched || disable_pending || dm4310.zero_state==1U)
    {
        return false;
    }
    return Special(0xFCU);
}

int32_t Dm4310_SetAcceleration(float acceleration)
{
    if (disable_latched) return -3;
    if (!isfinite(acceleration) || acceleration < 0.01f || acceleration > 1000.0f) return -1;
    if (dm4310.zero_state == 1U) return -14;
    if (dm4310.motion_state == 1U || (dm4310.online && fabsf(dm4310.velocity_rad_s) >= 0.1f)) return -15;
    dm4310.acceleration_rad_s2 = acceleration;
    ++dm4310.motion_revision;
    return 1;
}

bool Dm4310_SetPosition(float position, float velocity)
{
    uint32_t now = HAL_GetTick();
    if (disable_latched || disable_pending || dm4310.zero_state == 1U ||
        !bus || dm4310.start_status != HAL_OK || !dm4310.online ||
        now - dm4310.updated_ms >= 500U || dm4310.state != 1U ||
        !isfinite(position) || !isfinite(velocity) || fabsf(position) > 12.5f || velocity <= 0.0f) return false;
    /* A repeated identical target must not restart its acceleration ramp. */
    if (streaming && position == target_position && velocity == target_velocity) return true;
    float from = streaming ? dm4310.command_position_rad : dm4310.position_rad;
    float speed = streaming ? dm4310.command_velocity_rad_s : dm4310.velocity_rad_s;
    if (!streaming && fabsf(speed) < 0.02f) speed = 0.0f; /* Feedback quantization. */
    DmTrajectory next;
    if (!DmTrajectory_Build(&next, from, speed, position, velocity, dm4310.acceleration_rad_s2)) return false;
    if (streaming) (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    trajectory = next; target_position = position; target_velocity = velocity;
    dm4310.goal_rad = position; dm4310.velocity_limit_rad_s = velocity;
    dm4310.command_position_rad = from; dm4310.command_velocity_rad_s = speed;
    dm4310.remaining_s = next.total_s;
    dm4310.motion_state = next.total_s > 0.0f ? 1U : 2U;
    streaming = true; profile_ms = now; last_tx_ms = now - 20U;
    return true;
}

bool Dm4310_Hold(void)
{
    uint32_t now = HAL_GetTick();
    if (disable_latched || disable_pending || dm4310.zero_state == 1U ||
        !dm4310.online || now - dm4310.updated_ms >= 500U || dm4310.state != 1U) return false;
    CancelProfile(2U);
    target_position = dm4310.position_rad; target_velocity = 0.3f;
    memset(&trajectory, 0, sizeof(trajectory));
    trajectory.start_position = trajectory.goal = target_position;
    dm4310.command_position_rad = dm4310.goal_rad = target_position;
    dm4310.velocity_limit_rad_s = target_velocity;
    streaming = true; profile_ms = now; last_tx_ms = now - 20U;
    return true;
}

bool Dm4310_Disable(void)
{
    CancelProfile(4U);
    disable_pending = true;
    if (bus)
    {
        (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
    return true;
}

int32_t Dm4310_SetZero(void)
{
    uint32_t now=HAL_GetTick();
    if(disable_latched)return -3;
    if(!bus||dm4310.start_status!=HAL_OK||!dm4310.online||now-dm4310.updated_ms>=500U)return -4;
    if(dm4310.zero_state==1U)return -14;
    if(dm4310.state!=0U||disable_pending)return -12;
    if(!isfinite(dm4310.velocity_rad_s)||fabsf(dm4310.velocity_rad_s)>0.1f)return -13;
    CancelProfile(4U);target_position=0.0f;target_velocity=0.0f;
    (void)HAL_CAN_AbortTxRequest(bus,CAN_TX_MAILBOX0|CAN_TX_MAILBOX1|CAN_TX_MAILBOX2);
    if(!Special(0xFEU))return -4;
    zero_baseline=dm4310.received;dm4310.zero_sent_ms=now;dm4310.zero_state=1U;++dm4310.zero_requests;
    last_tx_ms=now;last_status_ms=now-100U;return 1;
}

void Dm4310_LatchDisable(void)
{
    disable_latched = true;
    if(dm4310.zero_state==1U)dm4310.zero_state=4U;
    CancelProfile(4U);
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
        if (dm4310.state != 1U)
        {
            CancelProfile(dm4310.state == 0U ? 4U : 3U);
        }
    }
    if (now - dm4310.updated_ms >= 500U)
    {
        dm4310.online = 0U;
        CancelProfile(3U);
    }
    if(dm4310.zero_state==1U){
        if(dm4310.received!=zero_baseline&&dm4310.online&&dm4310.state==0U&&fabsf(dm4310.position_rad)<0.02f&&fabsf(dm4310.velocity_rad_s)<0.1f){
            dm4310.zero_state=2U;++dm4310.zero_count;
        }else if(now-dm4310.zero_sent_ms>=1500U)dm4310.zero_state=3U;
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
        if (dm4310.motion_state == 1U && now - profile_ms > 100U) {
            /* Never jump ahead after a stalled main loop or prolonged CAN TX failure. */
            CancelProfile(5U);
            (void)HAL_CAN_AbortTxRequest(bus, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        } else {
            float elapsed = fminf(trajectory.total_s, trajectory.elapsed_s + (float)(now - profile_ms) * 0.001f);
            float position, velocity;
            DmTrajectory_Sample(&trajectory, elapsed, &position, &velocity);
            /* POS_VEL takes a positive speed cap, not a signed velocity feed-forward.
               The changing position is the trajectory; preserve the larger endpoint
               speed over this sample interval, and a small positive holding cap. */
            float cap = fmaxf(fminf(target_velocity, 0.01f), fmaxf(fabsf(velocity), fabsf(dm4310.command_velocity_rad_s)));
            uint8_t data[8];
            memcpy(data, &position, 4U); memcpy(data + 4, &cap, 4U);
            last_tx_ms = now;
            if (Send(0x100U + DM4310_CAN_ID, data)) {
                trajectory.elapsed_s = elapsed; profile_ms = now;
                dm4310.command_position_rad = position; dm4310.command_velocity_rad_s = velocity;
                dm4310.remaining_s = fmaxf(0.0f, trajectory.total_s - elapsed);
                dm4310.motion_state = elapsed < trajectory.total_s ? 1U : 2U;
            }
        }
    }
    /* DM firmware is request/reply: one enable reply alone cannot keep online
       status fresh while the user edits a target. Read status without motion. */
    if (!streaming && now - last_status_ms >= 100U)
    {
        const uint8_t query[8] = {DM4310_CAN_ID & 0xFFU, DM4310_CAN_ID >> 8, 0xCCU,0,0,0,0,0};
        last_status_ms = now;
        (void)Send(0x7FFU, query);
    }
}

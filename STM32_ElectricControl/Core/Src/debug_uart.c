#include "debug_uart.h"
#include "robot_can.h"
#include "zdt42_can.h"
#include "dm4310.h"
#include "usart.h"
#include "chassis.h"
#include <string.h>
#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "block_vision.h"
#endif

/* A5 5A, version=1, kind, sequence(u32), payload length(u16),
   payload, CRC16-CCITT(version..payload), all integers little endian. */
#define COMMAND_SIZE 44U
#define TELEMETRY_SIZE 292U
#define TX_SLOTS 8U
#define TX_SIZE 320U
#define TX_TIMEOUT_MS 100U /* 320 bytes take <28 ms at 115200 baud. */
volatile DebugUartStatus debug_uart;
static UART_HandleTypeDef *port;
static uint8_t rx_byte;
static volatile uint8_t rx_ring[512];
static volatile uint16_t rx_head, rx_tail;
static uint32_t handled_errors;
static uint8_t frame[COMMAND_SIZE];
static uint16_t frame_size;
static uint8_t tx_data[TX_SLOTS][TX_SIZE];
static uint16_t tx_size[TX_SLOTS];
static volatile uint8_t tx_head, tx_tail;
static volatile bool tx_busy;
static uint32_t tx_started_ms;
static uint32_t last_telemetry;
static uint32_t last_config_ms;
static bool awaiting;
static uint32_t waiting_sequence, waiting_count;
static uint8_t waiting_action;
typedef struct { uint32_t seq; uint8_t action; int8_t result; bool valid; } CachedAck;
static CachedAck cache[8];
static uint8_t cache_next;

static uint16_t Crc(const uint8_t *bytes, uint16_t size)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < size; ++i)
    {
        crc ^= (uint16_t)bytes[i] << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}
static uint32_t U32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void Put32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16); p[3] = (uint8_t)(value >> 24);
}
static float Float(const uint8_t *p)
{
    float value;
    memcpy(&value, p, sizeof(value));
    return value;
}
static void PutFloat(uint8_t *p, float value)
{
    memcpy(p, &value, sizeof(value));
}
static bool Queue(uint8_t kind, uint32_t sequence, const uint8_t *payload, uint16_t length)
{
    /* Reserve two queue entries for command replies. Status may be skipped;
       an ACK must not be dropped behind periodic telemetry. */
    uint8_t free_slots = (uint8_t)((tx_tail + TX_SLOTS - tx_head - 1U) % TX_SLOTS);
    if ((kind == 0x20U || kind == 0x21U) && free_slots <= 2U)
    {
        ++debug_uart.telemetry_skipped;
        return false;
    }
    uint8_t next = (uint8_t)((tx_head + 1U) % TX_SLOTS);
    if (next == tx_tail || length + 12U > TX_SIZE)
    {
        ++debug_uart.tx_dropped;
        return false;
    }
    uint8_t *p = tx_data[tx_head];
    p[0] = 0xA5U; p[1] = 0x5AU; p[2] = 1U; p[3] = kind;
    Put32(p + 4, sequence);
    p[8] = (uint8_t)length; p[9] = (uint8_t)(length >> 8);
    memcpy(p + 10, payload, length);
    uint16_t crc = Crc(p + 2, (uint16_t)(length + 8U));
    p[10U + length] = (uint8_t)crc;
    p[11U + length] = (uint8_t)(crc >> 8);
    tx_size[tx_head] = (uint16_t)(length + 12U);
    tx_head = next;
    return true;
}
static void Ack(uint32_t seq, uint8_t action, int8_t result, bool remember)
{
    uint8_t data[8] = {action, (uint8_t)result};
    Put32(data + 4, robot_can.commands);
    (void)Queue(0x11U, seq, data, sizeof(data));
    if (remember)
    {
        cache[cache_next] = (CachedAck){seq, action, result, true};
        cache_next = (uint8_t)((cache_next + 1U) % 8U);
    }
}
static void Command(void)
{
    uint32_t sequence = U32(frame + 4);
    const uint8_t *p = frame + 10;
    uint8_t action = p[0];
    for (unsigned i = 0U; i < 8U; ++i)
    {
        if (cache[i].valid && cache[i].seq == sequence)
        {
            ++debug_uart.ack_replays;
            Ack(sequence, cache[i].action, cache[i].result, false);
            return;
        }
    }
    if (awaiting && waiting_sequence == sequence)
    {
        return;
    }
    if (action == ROBOT_DISABLE_ALL)
    {
        if (awaiting)
        {
            Ack(waiting_sequence, waiting_action, -3, true);
            awaiting = false;
        }
        RobotCan_LatchDisable();
        Ack(sequence, action, 1, true);
        return;
    }
    if (awaiting || robot_can.request != ROBOT_IDLE)
    {
        Ack(sequence, action, -2, true);
        return;
    }
    if (action == 0U)
    {
        Ack(sequence, action, 1, true);
        return;
    }
    if (action > ROBOT_MOTION_CONFIG)
    {
        Ack(sequence, action, -1, true);
        return;
    }
    robot_can.address = p[1];
    robot_can.speed_rpm = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
    robot_can.acceleration = p[4];
    robot_can.position_pulses = (int32_t)U32(p + 8);
    robot_can.gimbal_rad = Float(p + 12);
    robot_can.gimbal_speed_rad_s = Float(p + 16);
    robot_can.chassis_vx = Float(p + 20);
    robot_can.chassis_vy = Float(p + 24);
    robot_can.chassis_omega = Float(p + 28);
    if (action == ROBOT_STRAFE_TRIM || action == ROBOT_MOTION_CONFIG)
        for (unsigned i = 0; i < 6; ++i) robot_can.strafe_trim[i] = Float(p + 8U + 4U*i);
    waiting_count = robot_can.commands;
    waiting_sequence = sequence;
    waiting_action = action;
    awaiting = true;
    robot_can.request = (RobotRequest)action;
    ++debug_uart.valid_commands;
}
static void Parse(uint8_t byte)
{
    frame[frame_size++] = byte;
    while (frame_size)
    {
        if (frame[0] == 0xA5U && (frame_size == 1U || frame[1] == 0x5AU))
        {
            if (frame_size < 10U)
            {
                return;
            }
            if (frame[2] == 1U && frame[3] == 0x10U && frame[8] == 32U && frame[9] == 0U)
            {
                if (frame_size < COMMAND_SIZE)
                {
                    return;
                }
                uint16_t supplied = (uint16_t)frame[42] | ((uint16_t)frame[43] << 8);
                if (Crc(frame + 2, 40U) == supplied)
                {
                    Command();
                    frame_size = 0U;
                    return;
                }
                ++debug_uart.crc_errors;
            }
        }
        --frame_size;
        memmove(frame, frame + 1, frame_size);
    }
}
static void Telemetry(uint32_t now)
{
    uint8_t p[TELEMETRY_SIZE] = {0};
    Put32(p, now);
#if defined(ZDT42_VISION_TARGET)
    Put32(p + 4, 2U);
#else
    Put32(p + 4, 1U);
#endif
    uint32_t flags = robot_can.vision_enabled | (robot_can.disable_latched << 8);
#if defined(ZDT42_VISION_TARGET)
    if (BlockVision_IsEnabled()) flags |= 2U;
    if (BLOCK_ONLY_TEST) flags |= 4U;
#endif
    Put32(p + 8, flags);
    Put32(p + 12, debug_uart.rx_errors + debug_uart.crc_errors + debug_uart.tx_errors);
    Put32(p + 16, debug_uart.tx_dropped);
    Put32(p + 20, zdt42_bus.tx_errors);
    Put32(p + 24, zdt42_bus.bad_replies);
    Put32(p + 28, robot_can.commands);
    for (uint32_t i = 0U; i < ZDT42_MOTOR_COUNT; ++i)
    {
        uint8_t *row = p + 32U + i * 32U;
        const volatile Zdt42Status *status = &zdt42_status[i];
        Put32(row, status->online);
        Put32(row + 4, now - status->updated_ms);
        PutFloat(row + 8, status->position_deg);
        Put32(row + 12, (uint32_t)status->speed_rpm);
        PutFloat(row + 16, status->error_deg);
        Put32(row + 20, status->motor_flags);
        Put32(row + 24, (uint32_t)zdt42_results[i]);
        Put32(row + 28, status->position_done_count);
    }
    Put32(p + 224, dm4310.online);
    Put32(p + 228, now - dm4310.updated_ms);
    Put32(p + 232, dm4310.state);
    Put32(p + 236, dm4310.feedback_id);
    PutFloat(p + 240, dm4310.position_rad);
    PutFloat(p + 244, dm4310.velocity_rad_s);
    PutFloat(p + 248, dm4310.torque_nm);
    Put32(p + 252, dm4310.mos_temperature);
    Put32(p + 256, dm4310.rotor_temperature);
    Put32(p + 260, dm4310.tx_errors);
#if defined(ZDT42_VISION_TARGET)
    Put32(p + 264, line_follow.state);
    Put32(p + 268, (uint32_t)(int32_t)line_follow.error_px);
    Put32(p + 272, (uint32_t)(int32_t)line_follow.steer);
    Put32(p + 276, line_follow.received_frames);
    PutFloat(p + 280, line_follow.kp);
    PutFloat(p + 284, line_follow.ki);
    PutFloat(p + 288, line_follow.kd);
#endif
    (void)Queue(0x20U, now, p, sizeof(p));
}
static void Configuration(uint32_t now)
{
    uint8_t p[96] = {0};
    Put32(p, 2U); Put32(p+4, chassis_trim_revision);
    for (unsigned d=0; d<2; ++d)
        for (unsigned i=0; i<6; ++i) PutFloat(p+8+24*d+4*i, chassis_strafe_trim[d].value[i]);
    Put32(p+56, dm4310.tx_frames); Put32(p+60, dm4310.start_status);
    Put32(p+64, Dm4310_GetSpecialId());
#if defined(ZDT42_VISION_TARGET)
    Put32(p+68, BlockVision_IsEnabled());
#endif
    for (unsigned i=0; i<6; ++i) PutFloat(p+72+4*i, chassis_motion_config[i]);
    (void)Queue(0x21U, now, p, sizeof(p));
}
void DebugUart_Init(UART_HandleTypeDef *uart)
{
    port = uart;
    (void)HAL_UART_Receive_IT(port, &rx_byte, 1U);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == port)
    {
        uint16_t next = (uint16_t)((rx_head + 1U) % sizeof(rx_ring));
        if (next == rx_tail)
        {
            ++debug_uart.rx_errors;
        }
        else
        {
            rx_ring[rx_head] = rx_byte;
            rx_head = next;
        }
        ++debug_uart.rx_bytes;
        (void)HAL_UART_Receive_IT(port, &rx_byte, 1U);
    }
#if defined(ZDT42_VISION_TARGET)
    else if (uart == &huart2)
    {
        BlockVision_RxCplt(uart);   /* 物块 K230 $BLOCKS */
    }
    else
    {
        LineFollow_RxCplt(uart);
    }
#endif
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == port && tx_busy)
    {
        tx_tail = (uint8_t)((tx_tail + 1U) % TX_SLOTS);
        tx_busy = false;
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == port)
    {
        ++debug_uart.rx_errors;
    }
#if defined(ZDT42_VISION_TARGET)
    else
    {
        LineFollow_UartError(uart);
    }
#endif
}
void DebugUart_Poll(void)
{
    if (!port)
    {
        return;
    }
    if (port->RxState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Receive_IT(port, &rx_byte, 1U);
    }
    if (handled_errors != debug_uart.rx_errors)
    {
        handled_errors = debug_uart.rx_errors;
        rx_tail = rx_head;
        frame_size = 0U;
    }
    if (awaiting && robot_can.commands != waiting_count && robot_can.request == ROBOT_IDLE)
    {
        Ack(waiting_sequence, waiting_action, (int8_t)robot_can.accepted, true);
        awaiting = false;
    }
    uint16_t end = rx_head;
    while (rx_tail != end)
    {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % sizeof(rx_ring));
        Parse(byte);
        /* Give RobotCan_Poll() a turn before consuming the next command.
           USB-TTL can deliver several complete frames in the same RX batch. */
        if (awaiting)
        {
            break;
        }
    }
    uint32_t now = HAL_GetTick();
    if (now - last_config_ms >= 500U)
    {
        last_config_ms = now;
        Configuration(now);
    }
    if (tx_busy && now - tx_started_ms >= TX_TIMEOUT_MS)
    {
        /* Recover a transfer whose completion interrupt never arrived.
           The host can recover a missing velocity ACK using the same seq. */
        (void)HAL_UART_AbortTransmit(port);
        if (tx_busy)
        {
            tx_tail = (uint8_t)((tx_tail + 1U) % TX_SLOTS);
            tx_busy = false;
            ++debug_uart.tx_errors;
        }
    }
    if (now - last_telemetry >= 100U)
    {
        last_telemetry = now;
        Telemetry(now);
    }
    if (!tx_busy && tx_tail != tx_head)
    {
        tx_started_ms = now;
        tx_busy = true;
        if (HAL_UART_Transmit_IT(port, tx_data[tx_tail], tx_size[tx_tail]) != HAL_OK)
        {
            tx_busy = false;
        }
    }
}

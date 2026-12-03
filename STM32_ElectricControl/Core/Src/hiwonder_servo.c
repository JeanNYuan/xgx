#include "hiwonder_servo.h"
#include <string.h>

#define RING_SIZE 128U
#define FRAME_SIZE 16U
#define QUERY_INTERVAL_MS 40U
#define QUERY_TIMEOUT_MS 30U
#define TX_TIMEOUT_MS 30U

enum
{
    MOVE = 1,
    STOP = 12,
    TEMP = 26,
    VIN = 27,
    POS = 28,
    MODE_WRITE = 29,
    MODE_READ = 30,
    LOAD_WRITE = 31,
    LOAD_READ = 32
};
static const uint8_t query_cmd[HIWONDER_FIELD_COUNT] = {POS, VIN, TEMP, LOAD_READ, MODE_READ};
static const uint8_t servo_ids[HIWONDER_SERVO_COUNT] = {7U, 8U};
volatile HiwonderServoStatus hiwonder_servo[HIWONDER_SERVO_COUNT];
typedef struct
{
    UART_HandleTypeDef *uart;
    uint8_t rx_byte, tx[FRAME_SIZE], frame[FRAME_SIZE], size;
    volatile uint8_t ring[RING_SIZE], head, tail;
    volatile bool tx_busy;
    bool query_pending;
    uint8_t query_index, expected_cmd;
    uint32_t last_query_ms, query_ms, tx_ms, last_rx_ms, last_unload_ms, handled_errors;
    HiwonderAction queued, tx_action;
    uint16_t position, duration;
    bool unload_sent;
} ServoLink;
static ServoLink links[HIWONDER_SERVO_COUNT];
static bool latched;

static int LinkIndex(const UART_HandleTypeDef *uart)
{
    for (unsigned i = 0; i < HIWONDER_SERVO_COUNT; i++)
        if (uart && links[i].uart == uart)
            return (int)i;
    return -1;
}
bool HiwonderServo_OwnsUart(const UART_HandleTypeDef *uart)
{
    return LinkIndex(uart) >= 0;
}
static bool Fresh(unsigned i, unsigned field, uint32_t now)
{
    return (hiwonder_servo[i].valid & (1U << field)) != 0U &&
           now - hiwonder_servo[i].updated_ms[field] < HIWONDER_SERVO_STALE_MS;
}
static void Arm(ServoLink *link)
{
    if (link->uart && link->uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(link->uart, &link->rx_byte, 1U);
}
void HiwonderServo_Init(UART_HandleTypeDef *a, UART_HandleTypeDef *b)
{
    memset(links, 0, sizeof(links));
    memset((void *)hiwonder_servo, 0, sizeof(hiwonder_servo));
    latched = false;
    links[0].uart = a;
    links[1].uart = b;
    for (unsigned i = 0; i < HIWONDER_SERVO_COUNT; i++)
    {
        hiwonder_servo[i].id = servo_ids[i];
        links[i].last_query_ms = HAL_GetTick() - QUERY_INTERVAL_MS;
        Arm(&links[i]);
    }
}
void HiwonderServo_RxCplt(UART_HandleTypeDef *uart)
{
    int i = LinkIndex(uart);
    if (i < 0)
        return;
    ServoLink *link = &links[i];
    if (HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        ++hiwonder_servo[i].rx_errors;
        return;
    }
    uint8_t next = (uint8_t)((link->head + 1U) % RING_SIZE);
    ++hiwonder_servo[i].rx_bytes;
    if (next == link->tail)
        ++hiwonder_servo[i].rx_errors;
    else
    {
        link->ring[link->head] = link->rx_byte;
        link->head = next;
    }
    Arm(link);
}
void HiwonderServo_TxCplt(UART_HandleTypeDef *uart)
{
    int i = LinkIndex(uart);
    if (i < 0)
        return;
    ServoLink *link = &links[i];
    link->tx_busy = false;
    if (link->tx_action != HIWONDER_IDLE)
    {
        hiwonder_servo[i].result = 2;
        link->tx_action = HIWONDER_IDLE;
    }
}
void HiwonderServo_UartError(UART_HandleTypeDef *uart)
{
    int i = LinkIndex(uart);
    if (i >= 0)
        ++hiwonder_servo[i].rx_errors;
}
static void Consume(ServoLink *link, uint8_t n)
{
    link->size -= n;
    memmove(link->frame, link->frame + n, link->size);
}
static void Decode(unsigned i, uint32_t now)
{
    ServoLink *link = &links[i];
    const uint8_t *p = link->frame;
    if (p[2] != servo_ids[i])
        return;
    unsigned field = HIWONDER_FIELD_COUNT;
    for (unsigned f = 0; f < HIWONDER_FIELD_COUNT; f++)
        if (query_cmd[f] == p[4])
        {
            field = f;
            break;
        }
    if (field == HIWONDER_FIELD_COUNT)
        return;
    uint8_t length = (field == HIWONDER_POS || field == HIWONDER_VOLTAGE) ? 5U
                     : field == HIWONDER_MODE                             ? 7U
                                                                          : 4U;
    if (p[3] != length)
        return; /* Ignore transmit echoes and unrelated packets. */
    uint32_t value = p[5];
    if (field == HIWONDER_POS || field == HIWONDER_VOLTAGE)
        value |= (uint32_t)p[6] << 8;
    if ((field == HIWONDER_LOAD || field == HIWONDER_MODE) && value > 1U)
    {
        ++hiwonder_servo[i].bad_frames;
        return;
    }
    switch (field)
    {
    case HIWONDER_POS:
        hiwonder_servo[i].position = (value >= 0x8000U) ? (int32_t)value - 65536 : (int32_t)value;
        break;
    case HIWONDER_VOLTAGE:
        hiwonder_servo[i].voltage_mv = value;
        break;
    case HIWONDER_TEMP:
        hiwonder_servo[i].temperature_c = value;
        break;
    case HIWONDER_LOAD:
        hiwonder_servo[i].loaded = value;
        break;
    case HIWONDER_MODE:
        hiwonder_servo[i].mode = value;
        break;
    default:
        return;
    }
    hiwonder_servo[i].valid |= 1U << field;
    hiwonder_servo[i].updated_ms[field] = now;
    ++hiwonder_servo[i].received;
    if (link->query_pending && p[4] == link->expected_cmd)
        link->query_pending = false;
}
static void Parse(unsigned i, uint8_t b, uint32_t now)
{
    ServoLink *link = &links[i];
    if (link->size && now - link->last_rx_ms > 20U)
        link->size = 0U;
    link->last_rx_ms = now;
    link->frame[link->size++] = b;
    while (link->size)
    {
        uint8_t *p = link->frame;
        if (p[0] == 0x55U && (link->size < 2U || p[1] == 0x55U))
        {
            if (link->size < 4U)
                return;
            uint8_t length = p[3];
            if (length >= 3U && length <= FRAME_SIZE - 3U)
            {
                uint8_t total = (uint8_t)(length + 3U);
                if (link->size < total)
                    return;
                uint8_t sum = 0U;
                for (unsigned n = 2; n < total; n++)
                    sum = (uint8_t)(sum + p[n]);
                if (sum == 0xFFU)
                {
                    Decode(i, now);
                    Consume(link, total);
                    continue;
                }
                ++hiwonder_servo[i].bad_frames;
            }
            else
                ++hiwonder_servo[i].bad_frames;
        }
        Consume(link, 1U);
    }
}
static bool Send(unsigned i, uint8_t cmd, const uint8_t *data, uint8_t count, HiwonderAction action,
                 uint32_t now)
{
    ServoLink *link = &links[i];
    if (link->tx_busy || !link->uart)
        return false;
    uint8_t *b = link->tx;
    uint8_t length = (uint8_t)(count + 3U), sum = 0U;
    b[0] = 0x55U;
    b[1] = 0x55U;
    b[2] = servo_ids[i];
    b[3] = length;
    b[4] = cmd;
    if (count)
        memcpy(b + 5, data, count);
    for (unsigned n = 2; n < 5U + count; n++)
        sum = (uint8_t)(sum + b[n]);
    b[5U + count] = (uint8_t)~sum;
    link->tx_busy = true;
    link->tx_ms = now;
    link->tx_action = action;
    HAL_StatusTypeDef result = HAL_UART_Transmit_IT(link->uart, b, (uint16_t)(count + 6U));
    if (result != HAL_OK)
    {
        link->tx_busy = false;
        link->tx_action = HIWONDER_IDLE;
        ++hiwonder_servo[i].tx_errors;
        if (action != HIWONDER_IDLE)
            hiwonder_servo[i].result = -4;
        return false;
    }
    ++hiwonder_servo[i].tx_frames;
    return true;
}
static bool ControlReady(unsigned i, uint32_t now)
{
    /* Voltage is reported for diagnostics. Do not impose a second, fixed
       voltage threshold here; servo protection settings are not modified. */
    return Fresh(i, HIWONDER_POS, now) && Fresh(i, HIWONDER_VOLTAGE, now);
}
int32_t HiwonderServo_Request(HiwonderAction action, uint32_t id, uint32_t position,
                              uint32_t duration)
{
    unsigned i;
    for (i = 0; i < HIWONDER_SERVO_COUNT; i++)
        if (id == servo_ids[i])
            break;
    if (i == HIWONDER_SERVO_COUNT || action < HIWONDER_MOVE || action > HIWONDER_POSITION_MODE)
        return -1;
    ServoLink *link = &links[i];
    const uint32_t now = HAL_GetTick();
    if (!link->uart)
        return -7;
    if (latched && action != HIWONDER_STOP && action != HIWONDER_UNLOAD &&
        action != HIWONDER_REFRESH)
        return -3;
    if (action == HIWONDER_MOVE && (position > 1000U || duration > 30000U))
        return -1;
    if (action == HIWONDER_MOVE || action == HIWONDER_ENABLE || action == HIWONDER_POSITION_MODE)
    {
        if (!ControlReady(i, now))
            return -7;
        if (action == HIWONDER_MOVE &&
            (!Fresh(i, HIWONDER_LOAD, now) || !Fresh(i, HIWONDER_MODE, now) ||
             !hiwonder_servo[i].loaded || hiwonder_servo[i].mode))
            return -9;
    }
    if (action == HIWONDER_REFRESH)
    {
        link->query_index = 0U;
        link->last_query_ms = now - QUERY_INTERVAL_MS;
        return 1;
    }
    if (link->queued != HIWONDER_IDLE && action != HIWONDER_STOP && action != HIWONDER_UNLOAD)
        return -2;
    link->queued = action;
    link->position = (uint16_t)position;
    link->duration = (uint16_t)duration;
    hiwonder_servo[i].result = 1;
    return 1;
}
void HiwonderServo_LatchDisable(void)
{
    latched = true;
    for (unsigned i = 0; i < HIWONDER_SERVO_COUNT; i++)
    {
        ServoLink *link = &links[i];
        link->queued = HIWONDER_IDLE;
        if (link->uart && link->tx_busy)
            (void)HAL_UART_AbortTransmit(link->uart);
        link->tx_busy = false;
        link->tx_action = HIWONDER_IDLE;
        link->query_pending = false;
        link->unload_sent = false;
    }
}
void HiwonderServo_Poll(void)
{
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < HIWONDER_SERVO_COUNT; i++)
    {
        ServoLink *link = &links[i];
        if (!link->uart)
            continue;
        uint32_t errors = hiwonder_servo[i].rx_errors;
        if (errors != link->handled_errors)
        {
            link->handled_errors = errors;
            link->tail = link->head;
            link->size = 0;
        }
        Arm(link);
        uint8_t end = link->head;
        while (link->tail != end)
        {
            uint8_t b = link->ring[link->tail];
            link->tail = (uint8_t)((link->tail + 1U) % RING_SIZE);
            Parse(i, b, now);
        }
        hiwonder_servo[i].online = Fresh(i, HIWONDER_POS, now) ? 1U : 0U;
        if (link->tx_busy && now - link->tx_ms >= TX_TIMEOUT_MS)
        {
            (void)HAL_UART_AbortTransmit(link->uart);
            link->tx_busy = false;
            ++hiwonder_servo[i].tx_errors;
            if (link->tx_action != HIWONDER_IDLE)
                hiwonder_servo[i].result = -4;
            link->tx_action = HIWONDER_IDLE;
        }
        if (link->query_pending && now - link->query_ms >= QUERY_TIMEOUT_MS)
        {
            link->query_pending = false;
            ++hiwonder_servo[i].timeouts;
        }
        if (link->tx_busy)
            continue;
        if (latched && (!link->unload_sent || now - link->last_unload_ms >= 100U) &&
            (!link->unload_sent || !Fresh(i, HIWONDER_LOAD, now) || hiwonder_servo[i].loaded))
        {
            uint8_t off = 0U;
            if (Send(i, LOAD_WRITE, &off, 1, HIWONDER_UNLOAD, now))
            {
                link->last_unload_ms = now;
                link->unload_sent = true;
                link->queued = HIWONDER_IDLE;
            }
            continue;
        }
        if (link->queued != HIWONDER_IDLE)
        {
            HiwonderAction action = link->queued;
            if ((action == HIWONDER_MOVE || action == HIWONDER_ENABLE ||
                 action == HIWONDER_POSITION_MODE) &&
                !ControlReady(i, now))
            {
                hiwonder_servo[i].result = -7;
                link->queued = HIWONDER_IDLE;
                continue;
            }
            if (link->query_pending && action != HIWONDER_UNLOAD && action != HIWONDER_STOP)
                continue;
            if (action == HIWONDER_MOVE &&
                (!Fresh(i, HIWONDER_LOAD, now) || !Fresh(i, HIWONDER_MODE, now) ||
                 !hiwonder_servo[i].loaded || hiwonder_servo[i].mode))
            {
                hiwonder_servo[i].result = -9;
                link->queued = HIWONDER_IDLE;
                continue;
            }
            uint8_t cmd = STOP, data[4] = {0}, count = 0;
            switch (action)
            {
            case HIWONDER_MOVE:
                cmd = MOVE;
                data[0] = (uint8_t)link->position;
                data[1] = (uint8_t)(link->position >> 8);
                data[2] = (uint8_t)link->duration;
                data[3] = (uint8_t)(link->duration >> 8);
                count = 4;
                break;
            case HIWONDER_ENABLE:
                cmd = LOAD_WRITE;
                data[0] = 1;
                count = 1;
                break;
            case HIWONDER_UNLOAD:
                cmd = LOAD_WRITE;
                count = 1;
                break;
            case HIWONDER_POSITION_MODE:
                cmd = MODE_WRITE;
                count = 4;
                break;
            default:
                break;
            }
            /* A started movement packet is never periodically replayed. */
            (void)Send(i, cmd, data, count, action, now);
            link->queued = HIWONDER_IDLE;
            if (action == HIWONDER_ENABLE || action == HIWONDER_UNLOAD)
                hiwonder_servo[i].valid &= ~(1U << HIWONDER_LOAD);
            if (action == HIWONDER_POSITION_MODE)
                hiwonder_servo[i].valid &= ~(1U << HIWONDER_MODE);
            continue;
        }
        if (link->query_pending || now - link->last_query_ms < QUERY_INTERVAL_MS)
            continue;
        uint8_t cmd = query_cmd[link->query_index];
        if (Send(i, cmd, 0, 0, HIWONDER_IDLE, now))
        {
            link->expected_cmd = cmd;
            link->query_pending = true;
            link->query_ms = now;
            link->last_query_ms = now;
            link->query_index = (uint8_t)((link->query_index + 1U) % HIWONDER_FIELD_COUNT);
        }
    }
}

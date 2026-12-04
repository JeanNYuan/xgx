#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "vision_protocol.h"
#include "uart_rx_buffer.h"
#define VisionProtocol_Parse VisionProtocol_ParseBefore
#include "fixtures/vision_protocol_before.c.inc"
#undef VisionProtocol_Parse

static uint32_t random_state = 407230U;
static uint32_t Random(void)
{
    random_state = random_state * 1664525U + 1013904223U;
    return random_state;
}
static void Equal(const char *line)
{
    VisionFrame before = {0}, after = {0};
    bool a = VisionProtocol_ParseBefore(line, &before);
    bool b = VisionProtocol_Parse(line, &after);
    assert(a == b);
    if (!a)
        return;
    assert(before.session == after.session && before.has_session == after.has_session &&
           before.phase == after.phase && before.color == after.color && before.dx == after.dx &&
           before.dy == after.dy && before.deg_x100 == after.deg_x100 &&
           before.aligned == after.aligned && before.state == after.state &&
           memcmp(before.order, after.order, sizeof(before.order)) == 0);
}
static void Reject(const char *line)
{
    VisionFrame frame;
    memset(&frame, 0x5a, sizeof(frame));
    VisionFrame before = frame;
    assert(!VisionProtocol_Parse(line, &frame));
    assert(memcmp(&frame, &before, sizeof(frame)) == 0);
}
static void RingBuffer(void)
{
    UartRxBuffer buffer = {0};
    uint8_t byte;
    for (unsigned round = 0; round < 50; ++round)
    {
        for (unsigned i = 0; i < 255; ++i)
            assert(UartRx_Push(&buffer, (uint8_t)i));
        assert(!UartRx_Push(&buffer, 0xff));
        uint8_t end = buffer.head;
        for (unsigned i = 0; i < 255; ++i)
        {
            assert(UartRx_PopUntil(&buffer, end, &byte));
            assert(byte == (uint8_t)i);
        }
        assert(!UartRx_PopUntil(&buffer, end, &byte));
    }
    assert(UartRx_Push(&buffer, 1));
    uint8_t end = buffer.head;
    assert(UartRx_Push(&buffer, 2));
    assert(UartRx_PopUntil(&buffer, end, &byte) && byte == 1);
    assert(!UartRx_PopUntil(&buffer, end, &byte));
    assert(UartRx_PopUntil(&buffer, buffer.head, &byte) && byte == 2);
    UartRx_Discard(&buffer);
    assert(buffer.head == buffer.tail);
}
int main(void)
{
    char line[128];
    static const int states[] = {0,1,2,8,9};
    for (unsigned i = 0; i < 50000; ++i)
    {
        uint32_t sid = Random();
        unsigned phase = Random() % 7;
        char color = "RGB?"[Random() % 4];
        int dx = (int)(Random() % 4001) - 2000;
        int dy = (int)(Random() % 4001) - 2000;
        int deg = (int)(Random() % 36001) - 18000;
        unsigned aligned = Random() % 2;
        int state = states[Random() % 5];
        snprintf(line,sizeof(line),"$P,%lu,%u,%c,%d,%d,%d,%u,%d",
                 (unsigned long)sid,phase,color,dx,dy,deg,aligned,state);
        Equal(line);
        snprintf(line,sizeof(line),"$P,%u,%c,%d,%d,%d,%u,%d",phase,color,dx,dy,deg,aligned,state);
        Equal(line);
        snprintf(line,sizeof(line),"$BLOCKS,%cGB,%d,%d,%d,%u,%d",color,dx,dy,deg,aligned,state);
        Equal(line);
    }
    Equal("$P,4294967295,6,R,-2000,2000,-18000,1,9");
    Equal("$P,+1,+4,R, -2,+3,0,1,2");
    Reject("$P,4294967296,4,R,0,0,0,1,2");
    Reject("$P,-1,4,R,0,0,0,1,2");
    Reject("$P,1,4,R,999999999999999999999999999999,0,0,1,2");
    Reject("$P,1,4,R,0,0,0,1,3");
    Reject("$P,1,4,R,0,0,0,1,2,extra");
    Reject("$P,1,4,R,0,0,0,1,");
    Reject("$P,1,4,RR,0,0,0,1,2");
    Reject("$P,1,4,R,0,0,0,1,2 ");
    RingBuffer();
    puts("PASS: 150000 protocol replays, numeric overflow rejection, ring wrap/full/snapshot");
}

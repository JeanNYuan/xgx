#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

enum
{
    VISION_TRACKING = 1,
    VISION_TARGET_REACHED = 2,
    VISION_LOST = 8
};
typedef struct
{
    uint32_t session;
    uint8_t phase, color, aligned, state;
    int16_t dx, dy, deg_x100;
    bool has_session;
    char order[4];
} VisionFrame;
/* Syntax/range validation only. Phase/session/target policy belongs to caller. */
bool VisionProtocol_Parse(const char *line, VisionFrame *frame);
#endif

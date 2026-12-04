#include "vision_protocol.h"
#include <stdio.h>
#include <string.h>

bool VisionProtocol_Parse(const char *text, VisionFrame *out)
{
    if (!text || !out)
        return false;
    int phase = 0, dx = 0, dy = 0, deg = 0, aligned = 0, state = 0, used = 0;
    unsigned session = 0;
    char color = '?', order[8] = {0};
    bool session_frame = false, legacy = false;
    if (sscanf(text, "$P,%u,%d,%c,%d,%d,%d,%d,%d%n", &session, &phase, &color, &dx, &dy, &deg,
               &aligned, &state, &used) == 8 &&
        text[used] == '\0')
        session_frame = true;
    else if (sscanf(text, "$P,%d,%c,%d,%d,%d,%d,%d%n", &phase, &color, &dx, &dy, &deg, &aligned,
                    &state, &used) == 7 &&
             text[used] == '\0')
    {
    }
    else if (sscanf(text, "$BLOCKS,%7[^,],%d,%d,%d,%d,%d%n", order, &dx, &dy, &deg, &aligned,
                    &state, &used) == 6 &&
             text[used] == '\0')
    {
        legacy = true;
        color = order[0];
    }
    else
        return false;
    if (phase < 0 || phase > 6 || (color != 'R' && color != 'G' && color != 'B' && color != '?') ||
        dx < -2000 || dx > 2000 || dy < -2000 || dy > 2000 || deg < -18000 || deg > 18000 ||
        aligned < 0 || aligned > 1 ||
        !(state == 0 || state == 1 || state == 2 || state == 8 || state == 9))
        return false;
    memset(out, 0, sizeof(*out));
    out->session = session;
    out->has_session = session_frame;
    out->phase = (uint8_t)phase;
    out->color = (uint8_t)color;
    out->aligned = (uint8_t)aligned;
    out->state = (uint8_t)state;
    out->dx = (int16_t)dx;
    out->dy = (int16_t)dy;
    out->deg_x100 = (int16_t)deg;
    if (legacy)
    {
        memcpy(out->order, order, 3);
        out->order[3] = 0;
    }
    return true;
}

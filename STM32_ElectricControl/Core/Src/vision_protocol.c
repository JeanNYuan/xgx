#include "vision_protocol.h"
#include <stddef.h>
#include <string.h>

/* Parsing stays bounded by the supplied line. No sscanf, heap allocation or
 * unchecked integer conversion is needed on the 50 Hz perception path. */
typedef struct
{
    const char *text;
    size_t size;
} Field;

static bool Fields(const char *cursor, Field *fields, unsigned capacity, unsigned *count)
{
    *count = 0U;
    for (;;)
    {
        if (*count == capacity)
            return false;
        const char *start = cursor;
        while (*cursor && *cursor != ',')
            ++cursor;
        fields[(*count)++] = (Field){start, (size_t)(cursor - start)};
        if (!*cursor)
            return true;
        ++cursor;
    }
}

static bool Space(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f';
}

static bool Magnitude(Field field, uint32_t limit, bool allow_negative, uint32_t *value,
                      bool *negative)
{
    size_t i = 0U;
    while (i < field.size && Space(field.text[i]))
        ++i;
    *negative = false;
    if (i < field.size && (field.text[i] == '+' || field.text[i] == '-'))
    {
        *negative = field.text[i++] == '-';
        if (*negative && !allow_negative)
            return false;
    }
    if (i == field.size)
        return false;
    *value = 0U;
    for (; i < field.size; ++i)
    {
        unsigned digit = (unsigned)(unsigned char)field.text[i] - (unsigned)'0';
        if (digit > 9U || digit > limit || *value > (limit - digit) / 10U)
            return false;
        *value = *value * 10U + digit;
    }
    return true;
}

static bool Number(Field field, int32_t minimum, int32_t maximum, int32_t *value)
{
    bool negative;
    uint32_t magnitude;
    uint32_t limit = (uint32_t)(-minimum > maximum ? -minimum : maximum);
    if (!Magnitude(field, limit, true, &magnitude, &negative))
        return false;
    *value = negative ? -(int32_t)magnitude : (int32_t)magnitude;
    return *value >= minimum && *value <= maximum;
}

bool VisionProtocol_Parse(const char *text, VisionFrame *out)
{
    if (!text || !out)
        return false;
    Field fields[8];
    unsigned count;
    bool legacy = strncmp(text, "$BLOCKS,", 8U) == 0;
    if (!legacy && strncmp(text, "$P,", 3U) != 0)
        return false;
    if (!Fields(text + (legacy ? 8U : 3U), fields, 8U, &count))
        return false;
    if ((legacy && count != 6U) || (!legacy && count != 7U && count != 8U))
        return false;

    VisionFrame frame = {0};
    unsigned i = 0U;
    int32_t value;
    if (!legacy && count == 8U)
    {
        bool negative;
        if (!Magnitude(fields[i++], UINT32_MAX, false, &frame.session, &negative))
            return false;
        frame.has_session = true;
    }
    if (!legacy)
    {
        if (!Number(fields[i++], 0, 6, &value))
            return false;
        frame.phase = (uint8_t)value;
        /* Preserve the old parser's diagnostic value for legacy $P frames.
         * has_session remains false; callers must not authenticate with it. */
        if (!frame.has_session)
            frame.session = frame.phase;
    }
    Field color = fields[i++];
    if (color.size == 0U || color.size > (legacy ? 7U : 1U))
        return false;
    frame.color = (uint8_t)color.text[0];
    if (!(frame.color == 'R' || frame.color == 'G' || frame.color == 'B' || frame.color == '?'))
        return false;
    if (legacy)
        memcpy(frame.order, color.text, color.size < 3U ? color.size : 3U);
    if (!Number(fields[i++], -2000, 2000, &value))
        return false;
    frame.dx = (int16_t)value;
    if (!Number(fields[i++], -2000, 2000, &value))
        return false;
    frame.dy = (int16_t)value;
    if (!Number(fields[i++], -18000, 18000, &value))
        return false;
    frame.deg_x100 = (int16_t)value;
    if (!Number(fields[i++], 0, 1, &value))
        return false;
    frame.aligned = (uint8_t)value;
    if (!Number(fields[i++], 0, 9, &value) ||
        !(value == 0 || value == 1 || value == 2 || value == 8 || value == 9))
        return false;
    frame.state = (uint8_t)value;
    *out = frame;
    return true;
}

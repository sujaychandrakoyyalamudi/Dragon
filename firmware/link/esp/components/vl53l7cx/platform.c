#include "platform.h"

enum { OK = 0, FAILED = 1 }; /* as ST's code expects it */

/* The three blocks we use, by ST's block numbers (vl53l7cx_api.h). */
enum { BLOCK_TARGETS = 0xDB84, BLOCK_DISTANCE = 0xDF44, BLOCK_STATUS = 0xE084 };

/*
 * Is it safe to hand this frame to vl53l7cx_get_ranging_data()?
 *
 * I2C has no checksum. A frame consists of blocks, each with a header that states
 * its length, and ST's function copies as many bytes as the header says into
 * arrays of fixed size: one flipped bit there, on a cable next to four motors,
 * would overwrite other memory. So this walks through the frame in the same way
 * and accepts it only if the blocks we asked for are there once each, with the
 * size they must have.
 *
 * The bytes are still in the order of the bus, four by four the wrong way round.
 */
static bool frame_is_sound(const uint8_t *raw, uint32_t size)
{
    unsigned found = 0;
    for (uint32_t i = 16; i < size; i += 4) {
        if (i + 4 > size) {
            return false;
        }
        const uint32_t head = (uint32_t)raw[i ^ 3u] | (uint32_t)raw[(i + 1u) ^ 3u] << 8 |
                              (uint32_t)raw[(i + 2u) ^ 3u] << 16 |
                              (uint32_t)raw[(i + 3u) ^ 3u] << 24;
        const uint32_t type = head & 0xFu;
        const uint32_t count = (head >> 4) & 0xFFFu;
        const uint32_t bytes = type > 1u && type < 0xDu ? type * count : count;
        uint32_t expected = 0;
        unsigned bit = 0;
        switch (head >> 16) {
        case BLOCK_TARGETS:
            expected = 64;
            bit = 1;
            break;
        case BLOCK_DISTANCE:
            expected = 128;
            bit = 2;
            break;
        case BLOCK_STATUS:
            expected = 64;
            bit = 4;
            break;
        default:
            break; /* ST's function skips it */
        }
        if (bit != 0) {
            if (bytes != expected || i + 4u + bytes > size || (found & bit) != 0) {
                return false;
            }
            found |= bit;
        }
        i += bytes;
    }
    return found == 7u;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size)
{
    /* Only frames are read from register 0 with more than 4 bytes. */
    const bool frame = reg == 0 && size > 4;
    if (!p->failed) {
        p->failed = (frame && size != DL_SENSOR_FRAME_BYTES) ||
                    !p->bus->read(p->channel, reg, values, size);
    }
    if (!p->failed && frame && !frame_is_sound(values, size)) {
        p->refused++;
        p->failed = true;
    }
    if (p->failed) {
        /* ST's code looks at the data before it looks at the result */
        memset(values, 0, frame ? DL_SENSOR_FRAME_BYTES : size);
        return FAILED;
    }
    return OK;
}

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value)
{
    return VL53L7CX_RdMulti(p, reg, value, 1);
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size)
{
    for (uint32_t done = 0; done < size && !p->failed; done += DL_SENSOR_CHUNK) {
        const uint32_t rest = size - done;
        p->failed = !p->bus->write(p->channel, (uint16_t)(reg + done), values + done,
                                   rest < DL_SENSOR_CHUNK ? rest : DL_SENSOR_CHUNK);
    }
    return p->failed ? FAILED : OK;
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value)
{
    return VL53L7CX_WrMulti(p, reg, &value, 1);
}

/* The sensor sends numbers with the highest byte first. */
void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    for (uint32_t i = 0; i + 4u <= size; i += 4) {
        const uint8_t b0 = buffer[i];
        const uint8_t b1 = buffer[i + 1];
        buffer[i] = buffer[i + 3];
        buffer[i + 1] = buffer[i + 2];
        buffer[i + 2] = b1;
        buffer[i + 3] = b0;
    }
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p, uint32_t ms)
{
    if (!p->failed) {
        p->bus->wait_ms(ms);
    }
    return OK;
}

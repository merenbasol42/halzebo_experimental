#include "tamr_protocol/protocol.h"

#include <string.h>

// Hatta giden boyutlar: derleyici araya dolgu baytı koyarsa iki taraf anlaşamaz
_Static_assert(sizeof(velocity_message_t) == 8, "velocity_message_t");
_Static_assert(sizeof(state_message_t) == 44, "state_message_t");
_Static_assert(sizeof(status_message_t) == 4, "status_message_t");

#define START_BYTE 0xA5u

/// CRC-16/CCITT-FALSE
static uint16_t crc16(const uint8_t* data, size_t size)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t shifted = (uint32_t)crc << 1;
            crc = (uint16_t)((crc & 0x8000u) ? shifted ^ 0x1021u : shifted);
        }
    }
    return crc;
}

size_t frame_encode(uint8_t type, const void* payload, uint8_t size, uint8_t* frame)
{
    if (size > FRAME_MAX_PAYLOAD) {
        return 0;
    }
    frame[0] = START_BYTE;
    frame[1] = type;
    frame[2] = size;
    memcpy(&frame[3], payload, size);
    const uint16_t crc = crc16(&frame[1], size + 2u);
    frame[size + 3u] = (uint8_t)(crc & 0xFFu);
    frame[size + 4u] = (uint8_t)(crc >> 8);
    return size + FRAME_OVERHEAD;
}

bool frame_push(frame_parser_t* parser, uint8_t byte)
{
    // Önceki çerçeve bittiyse yenisine başla
    if (parser->count >= 3u && parser->count == parser->buffer[2] + FRAME_OVERHEAD) {
        parser->count = 0;
    }
    if (parser->count == 0u && byte != START_BYTE) {
        return false;
    }
    parser->buffer[parser->count++] = byte;
    if (parser->count < 3u) {
        return false;
    }
    const uint8_t size = parser->buffer[2];
    if (size > FRAME_MAX_PAYLOAD) {
        ++parser->bad_frames;
        parser->count = 0;
        return false;
    }
    if (parser->count < size + FRAME_OVERHEAD) {
        return false;
    }
    const uint16_t crc = (uint16_t)(parser->buffer[size + 3u] | (parser->buffer[size + 4u] << 8));
    if (crc != crc16(&parser->buffer[1], size + 2u)) {
        ++parser->bad_frames;
        parser->count = 0;
        return false;
    }
    return true;
}

bool frame_read(const frame_parser_t* parser, uint8_t type, void* payload, uint8_t size)
{
    if (parser->buffer[1] != type || parser->buffer[2] != size) {
        return false;
    }
    memcpy(payload, &parser->buffer[3], size);
    return true;
}

#include "read_request.h"

static uint16_t modbus_crc(const uint8_t *bytes, size_t size)
{
    uint16_t crc = 0xffff;
    for (size_t index = 0; index < size; index++) {
        crc ^= bytes[index];
        for (unsigned bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
        }
    }
    return crc;
}

bool esc_prepare_read_request(uint8_t frame[ESC_READ_REQUEST_SIZE])
{
    if (frame[0] != 0x03 || frame[1] != 0x00 || frame[2] != 0x06) {
        return false;
    }
    // The app applies a second XOR to the read request body before BLE write.
    // Its CRC still covers the original UART representation.
    if (frame[3] == 0xff && frame[4] == 0x03) {
        static const uint8_t mask[] = {0xed, 0x92, 0x8c, 0x2f, 0x98, 0xc2};
        for (size_t i = 0; i < sizeof(mask); i++) {
            frame[3 + i] ^= mask[i];
        }
    }
    if (frame[3] != 0x12 || frame[4] != 0x91) {
        return false;
    }
    uint16_t expected = ((uint16_t)frame[9] << 8) | frame[10];
    return modbus_crc(frame, ESC_READ_REQUEST_SIZE - 2) == expected;
}

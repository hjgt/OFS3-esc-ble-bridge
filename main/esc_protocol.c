#include "esc_protocol.h"

enum { ESC_ADDRESS = 0x03, APP_ADDRESS = 0xff, READ = 0x03, WRITE_REGISTER = 0x06,
       FIRMWARE = 0x20, UPDATE_REGISTER = 0x1ad4, RESET_REGISTER = 0x1ade };

uint16_t esc_read_be16(const uint8_t *bytes)
{
    return ((uint16_t)bytes[0] << 8) | bytes[1];
}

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

static void xor_body(uint8_t *frame, size_t size)
{
    static const uint8_t mask[] = {
        0xed, 0x92, 0x8c, 0x2f, 0x98, 0xc2, 0xb3, 0x39,
        0x94, 0xb2, 0xff, 0xe3, 0x2a, 0xf7, 0xff, 0x02,
    };
    for (size_t index = 3; index < size - 2; index++) {
        frame[index] ^= mask[(index - 3) % sizeof(mask)];
    }
}

bool esc_prepare_request(uint8_t *frame, size_t size)
{
    if (size < 10 || size > ESC_FRAME_MAX || frame[0] != ESC_ADDRESS ||
        (size_t)esc_read_be16(frame + 1) + 5 != size) {
        return false;
    }

    uint16_t expected = esc_read_be16(frame + size - 2);
    // Try the received body first, then undo one application transport XOR.
    for (unsigned attempt = 0; attempt < 2; attempt++, xor_body(frame, size)) {
        uint8_t sender = frame[3];
        uint8_t command = frame[4];
        bool firmware = sender == APP_ADDRESS && command == FIRMWARE;
        bool control = size == 11 && sender == (APP_ADDRESS ^ 0xed) &&
                       (command == (READ ^ 0x92) || command == (WRITE_REGISTER ^ 0x92));
        if ((!firmware && !control) || modbus_crc(frame, size - 2) != expected) {
            continue;
        }
        if (control && command == (WRITE_REGISTER ^ 0x92)) {
            uint16_t address = esc_read_be16(frame + 5) ^ 0x8c2f;
            uint16_t value = esc_read_be16(frame + 7) ^ 0x98c2;
            if ((address != UPDATE_REGISTER && address != RESET_REGISTER) ||
                (value != 0x55 && value != 0xab)) {
                return false;
            }
            // The original bridge sends 0xab for these two operations.
            frame[8] = 0xab ^ 0xc2;
            uint16_t crc = modbus_crc(frame, size - 2);
            frame[size - 2] = crc >> 8;
            frame[size - 1] = crc & 0xff;
        }
        return true;
    }
    return false;
}

bool esc_reply_valid(const uint8_t *frame, size_t size)
{
    if (size < 7) {
        return false;
    }
    uint16_t received = esc_read_be16(frame + size - 2);
    uint16_t crc = modbus_crc(frame, size - 2);
    if (received == crc || received == (uint16_t)((crc << 8) | (crc >> 8))) {
        return true;
    }
    if (frame[0] == 0xdd) {
        uint16_t sum = 0;
        for (size_t index = 0; index < size - 2; index++) {
            sum += frame[index];
        }
        return received == sum;
    }
    return false;
}

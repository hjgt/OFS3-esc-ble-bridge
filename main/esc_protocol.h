#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { ESC_FRAME_MAX = 1033 };

uint16_t esc_read_be16(const uint8_t *bytes);
bool esc_prepare_request(uint8_t *frame, size_t size);
bool esc_reply_valid(const uint8_t *frame, size_t size);

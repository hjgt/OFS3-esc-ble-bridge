#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { ESC_READ_REQUEST_SIZE = 11 };

bool esc_prepare_read_request(uint8_t frame[ESC_READ_REQUEST_SIZE]);

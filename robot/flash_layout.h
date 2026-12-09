#pragma once

#include "hardware/flash.h"

// The robot image occupies the first MiB. OTA staging ends before the tuning journal.
#define STAGING_OFFSET (1024u * 1024u)
#define TUNING_OFFSET (PICO_FLASH_SIZE_BYTES - 2u * FLASH_SECTOR_SIZE)
#define STAGING_SIZE (TUNING_OFFSET - STAGING_OFFSET)
_Static_assert(TUNING_OFFSET > STAGING_OFFSET && STAGING_SIZE <= STAGING_OFFSET,
               "OTA staging must fit in the application area");

static inline uint32_t flash_crc32(const void *buffer, size_t length)
{
    const uint8_t *data = buffer;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
    }
    return ~crc;
}

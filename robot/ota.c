#include "ota.h"

#include <string.h>
#include "hardware/flash.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "protocol.h"

#define STAGING_OFFSET (1024u * 1024u)
#define STAGING_SIZE (PICO_FLASH_SIZE_BYTES - STAGING_OFFSET)
#define INSTALLED_MAGIC 0x0DA7A0DAu  // In watchdog scratch 0 across the reboot.

static volatile bool armed, in_progress, ready;
static uint32_t image_size, image_crc, written;

static uint32_t crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
    }
    return ~crc;
}

typedef struct {
    uint32_t offset;
    const uint8_t *data;
    size_t length;
} flash_job_t;

// Runs with core 0 paused and interrupts off (flash_safe_execute).
static void write_chunk(void *param)
{
    const flash_job_t *job = param;
    if (job->offset % FLASH_SECTOR_SIZE == 0) {
        flash_range_erase(STAGING_OFFSET + job->offset, FLASH_SECTOR_SIZE);
    }
    flash_range_program(STAGING_OFFSET + job->offset, job->data, job->length);
}

static size_t make_reply(uint8_t *reply, uint8_t status, uint32_t value)
{
    reply[0] = LINK_OTA_REPLY;
    reply[1] = status;
    memcpy(reply + 2, &value, 4);
    return 6;
}

size_t ota_handle(const uint8_t *packet, size_t length, uint8_t *reply)
{
    const uint8_t type = packet[0];
    if (type == LINK_OTA_BEGIN && length == 9) {
        if (armed) return make_reply(reply, OTA_ARMED, 0);
        memcpy(&image_size, packet + 1, 4);
        memcpy(&image_crc, packet + 5, 4);
        if (image_size == 0 || image_size > STAGING_SIZE) {
            return make_reply(reply, OTA_TOO_BIG, STAGING_SIZE);
        }
        written = 0;
        ready = false;
        in_progress = true;
        return make_reply(reply, OTA_OK, 0);
    }
    if (!in_progress) return make_reply(reply, OTA_NOT_STARTED, 0);

    if (type == LINK_OTA_DATA && length > 5) {
        uint32_t offset;
        memcpy(&offset, packet + 1, 4);
        const size_t count = length - 5;
        // A resent chunk that already arrived: just acknowledge it again.
        if (offset < written) return make_reply(reply, OTA_OK, written);
        if (offset != written || count > OTA_CHUNK || offset + count > image_size) {
            return make_reply(reply, OTA_BAD_OFFSET, written);
        }
        // Program whole 256-byte pages; pad the last chunk with erased bytes.
        static uint8_t page_buffer[OTA_CHUNK];
        const size_t padded = (count + FLASH_PAGE_SIZE - 1) & ~(size_t)(FLASH_PAGE_SIZE - 1);
        memset(page_buffer, 0xFF, padded);
        memcpy(page_buffer, packet + 5, count);
        flash_job_t job = {offset, page_buffer, padded};
        if (flash_safe_execute(write_chunk, &job, 500) != PICO_OK) {
            return make_reply(reply, OTA_FLASH_ERROR, written);
        }
        written += count;
        return make_reply(reply, OTA_OK, written);
    }

    if (type == LINK_OTA_END) {
        if (written != image_size) return make_reply(reply, OTA_BAD_OFFSET, written);
        const uint32_t crc = crc32((const uint8_t *)(XIP_BASE + STAGING_OFFSET), image_size);
        if (crc != image_crc) {
            in_progress = false;
            return make_reply(reply, OTA_CRC_FAIL, crc);
        }
        ready = true;
        return make_reply(reply, OTA_OK, crc);
    }
    return make_reply(reply, OTA_BAD_OFFSET, written);
}

bool ota_in_progress(void) { return in_progress; }

bool ota_just_installed(void)
{
    const bool installed = watchdog_hw->scratch[0] == INSTALLED_MAGIC;
    watchdog_hw->scratch[0] = 0;
    return installed;
}
bool ota_ready(void) { return ready; }
void ota_set_armed(bool value) { armed = value; }

// Everything from here runs from RAM: the flash it copies over holds the
// program itself. The flash_range_* functions also run from RAM.
static uint8_t sector[FLASH_SECTOR_SIZE];

static void __attribute__((noreturn)) __no_inline_not_in_flash_func(copy_and_reboot)(uint32_t size)
{
    for (uint32_t offset = 0; offset < size; offset += FLASH_SECTOR_SIZE) {
        const volatile uint8_t *source =
            (const volatile uint8_t *)(XIP_BASE + STAGING_OFFSET + offset);
        for (uint32_t i = 0; i < FLASH_SECTOR_SIZE; ++i) sector[i] = source[i];
        flash_range_erase(offset, FLASH_SECTOR_SIZE);
        flash_range_program(offset, sector, FLASH_SECTOR_SIZE);
    }
    // Mark the reboot as an install, not a crash: scratch 4 is what makes
    // watchdog_enable_caused_reboot() report a hung loop.
    watchdog_hw->scratch[0] = INSTALLED_MAGIC;
    watchdog_hw->scratch[4] = 0;
    watchdog_hw->ctrl = WATCHDOG_CTRL_TRIGGER_BITS;  // Reboot into the new image.
    for (;;) __asm volatile("nop");
}

void ota_apply(void)
{
    watchdog_disable();
    multicore_reset_core1();  // Stops Wi-Fi and everything else on core 1.
    save_and_disable_interrupts();
    copy_and_reboot(image_size);
}

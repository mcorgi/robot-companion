#include "tuning_store.h"

#include <stddef.h>
#include <string.h>
#include "flash_layout.h"
#include "pico/flash.h"

#define FORMAT_V1 0x54554E31u
#define PAGES_PER_SECTOR (FLASH_SECTOR_SIZE / FLASH_PAGE_SIZE)
#define PAGE_COUNT (2 * PAGES_PER_SECTOR)

typedef struct {
    uint32_t format;
    tuning_trial_t trial;
    uint32_t crc;
} record_t;
_Static_assert(sizeof(record_t) <= FLASH_PAGE_SIZE, "A trial must fit in one flash page");

static const record_t *record_at(unsigned page)
{
    return (const record_t *)(XIP_BASE + TUNING_OFFSET + page * FLASH_PAGE_SIZE);
}

static int find_page(uint32_t id)
{
    int latest = -1;
    for (unsigned i = 0; i < PAGE_COUNT; ++i) {
        const record_t *r = record_at(i);
        if (r->format != FORMAT_V1 || !r->trial.id || (id && r->trial.id != id)) continue;
        if (r->crc != flash_crc32(r, offsetof(record_t, crc))) continue;
        if (latest < 0 || (int32_t)(r->trial.id - record_at(latest)->trial.id) > 0) latest = i;
    }
    return latest;
}

const tuning_trial_t *tuning_store_find(uint32_t id)
{
    int page = find_page(id);
    return page < 0 ? NULL : &record_at(page)->trial;
}

typedef struct {
    unsigned page;
    union { uint8_t bytes[FLASH_PAGE_SIZE]; record_t record; } data;
} write_job_t;

static void write_page(void *arg)
{
    const write_job_t *job = arg;
    uint32_t offset = TUNING_OFFSET + job->page * FLASH_PAGE_SIZE;
    if (job->page % PAGES_PER_SECTOR == 0) flash_range_erase(offset, FLASH_SECTOR_SIZE);
    flash_range_program(offset, job->data.bytes, FLASH_PAGE_SIZE);
}

bool tuning_store_append(const tuning_trial_t *trial)
{
    int latest = find_page(0);
    static write_job_t job;
    job.page = (unsigned)(latest + 1) % PAGE_COUNT;
    // Skip any partially programmed pages left by interrupted saves. On crossing
    // a sector boundary, erase only the sector opposite the last intact record.
    while (job.page % PAGES_PER_SECTOR) {
        const uint8_t *bytes = (const uint8_t *)record_at(job.page);
        unsigned i = 0;
        while (i < FLASH_PAGE_SIZE && bytes[i] == 0xff) ++i;
        if (i == FLASH_PAGE_SIZE) break;
        job.page = (job.page + 1) % PAGE_COUNT;
    }
    memset(job.data.bytes, 0xff, sizeof job.data.bytes);
    record_t *r = &job.data.record;
    r->format = FORMAT_V1;
    r->trial = *trial;
    r->trial.id = latest < 0 ? 1 : record_at(latest)->trial.id + 1;
    if (!r->trial.id) r->trial.id = 1;
    r->crc = flash_crc32(r, offsetof(record_t, crc));
    if (flash_safe_execute(write_page, &job, 500) != PICO_OK) return false;
    return memcmp(record_at(job.page), job.data.bytes, FLASH_PAGE_SIZE) == 0;
}

#pragma once

#include <stdbool.h>
#include <stdint.h>

// On-flash format v1. Gains follow the parameter table order in tuning.c.
#define TUNING_GAIN_COUNT 20
#define TUNING_NOTE_SIZE 72
typedef struct {
    uint32_t id;
    uint8_t accepted, still;
    char note[TUNING_NOTE_SIZE];
    float before[TUNING_GAIN_COUNT], tested[TUNING_GAIN_COUNT];
} tuning_trial_t;

// ID 0 selects the latest intact entry. Returns NULL if none matches.
const tuning_trial_t *tuning_store_find(uint32_t id);
// Appends one trial, assigning its ID. Call with motors off on core 0.
bool tuning_store_append(const tuning_trial_t *trial);

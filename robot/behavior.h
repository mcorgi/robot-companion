#pragma once

#include <stdbool.h>
#include <stdint.h>

// Obstacle reaction: an obstacle under 200 mm (two readings in a row) makes the
// robot back up for 0.45 s, then turn up to 85 deg. It reacts again only after the
// range clears past 320 mm.
typedef enum { HOLD, BACK_UP, TURN } motion_t;
typedef struct {
    motion_t motion;
    uint32_t start_us;
    float start_yaw;
    bool responded;
} behavior_t;

void behavior_step(behavior_t *b, uint32_t now, float yaw, int range_mm,
                   bool confirmed_near);

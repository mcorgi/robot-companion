#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { HOLD, BACK_UP, TURN } motion_t;
typedef struct {
    motion_t motion;
    uint32_t start_us;
    float start_yaw;
    bool responded;
} behavior_t;

void behavior_step(behavior_t *b, uint32_t now, float yaw, int range_mm,
                   bool confirmed_near);

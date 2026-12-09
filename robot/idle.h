#pragma once

#include <stdbool.h>
#include <stdint.h>

// Wander mode's idle behavior: pauses a few seconds, then rolls a little,
// turns or wiggles, at random. It tracks where it is from wheel travel and
// yaw, and once it is more than half the leash from where it was left, rolls
// back toward that spot.
typedef enum { IDLE_PAUSE, IDLE_ROLL, IDLE_TURN, IDLE_WIGGLE } idle_action_t;
typedef struct {
    bool started;            // False: the next step takes the current spot as home.
    idle_action_t action;
    uint32_t start_us, length_us, seed;
    float direction;         // +1 forward / left, -1 back / right.
    float start_yaw, angle;  // For turns, degrees.
    float x, y, last_position;  // Counts from home, by wheel travel and yaw.
} idle_t;

// Call every balance step while idling; sets the speed (counts/s) and turn
// duty to request. Set started = false whenever something else drives.
void idle_step(idle_t *s, uint32_t now, float position, float yaw_deg, float roll_speed,
               float *speed, float *turn);
const char *idle_name(idle_action_t action);

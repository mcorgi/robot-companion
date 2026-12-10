#include "idle.h"

#include <math.h>
#include "config.h"

static uint32_t next_random(idle_t *s)  // xorshift32
{
    s->seed ^= s->seed << 13;
    s->seed ^= s->seed >> 17;
    s->seed ^= s->seed << 5;
    return s->seed;
}

static float uniform(idle_t *s, float low, float high)
{
    return low + (high - low) * (next_random(s) % 10000) / 10000.0f;
}

static void begin(idle_t *s, idle_action_t action, uint32_t now, float yaw)
{
    s->action = action;
    s->start_us = now;
    s->start_yaw = yaw;
    s->direction = next_random(s) % 2 ? 1.0f : -1.0f;
    switch (action) {
    case IDLE_PAUSE:
        s->length_us = (uint32_t)(uniform(s, IDLE_PAUSE_MIN_MS, IDLE_PAUSE_MAX_MS) * 1000);
        break;
    case IDLE_ROLL: {
        s->length_us = (uint32_t)(uniform(s, 0.8f, 1.6f) * 1e6f);
        // Past half the leash, roll whichever way (forward or back) heads home.
        const float distance = hypotf(s->x, s->y);
        if (distance > 0.5f * IDLE_LEASH_COUNTS) {
            const float heading = yaw * 3.14159265f / 180.0f;
            s->direction = -(s->x * cosf(heading) + s->y * sinf(heading)) >= 0 ? 1.0f : -1.0f;
        }
        break;
    }
    case IDLE_TURN:
        s->angle = uniform(s, IDLE_TURN_MIN_DEG, IDLE_TURN_MAX_DEG);
        s->length_us = 4000000;  // Give up if the turn stalls.
        break;
    case IDLE_WIGGLE:
        s->length_us = 900000;
        break;
    }
}

void idle_step(idle_t *s, uint32_t now, float position, float yaw_deg, float roll_speed,
               float *speed, float *turn)
{
    *speed = *turn = 0;
    if (!s->started) {
        s->started = true;
        if (!s->seed) s->seed = now | 1;
        s->x = s->y = 0;
        s->last_position = position;
        begin(s, IDLE_PAUSE, now, yaw_deg);
    }
    // Dead reckoning: each step's wheel travel along the current heading.
    const float heading = yaw_deg * 3.14159265f / 180.0f, moved = position - s->last_position;
    s->x += moved * cosf(heading);
    s->y += moved * sinf(heading);
    s->last_position = position;

    const uint32_t elapsed = now - s->start_us;
    bool done = elapsed >= s->length_us;
    switch (s->action) {
    case IDLE_PAUSE:
        if (done) {
            const uint32_t pick = next_random(s) % 10;  // 50% roll, 40% turn, 10% wiggle.
            begin(s, pick < 5 ? IDLE_ROLL : pick < 9 ? IDLE_TURN : IDLE_WIGGLE, now, yaw_deg);
            return;
        }
        break;
    case IDLE_ROLL:
        *speed = s->direction * roll_speed;
        break;
    case IDLE_TURN:
        *turn = s->direction * TURN_DUTY;
        done = done || fabsf(remainderf(yaw_deg - s->start_yaw, 360.0f)) >= s->angle;
        break;
    case IDLE_WIGGLE:
        *turn = (elapsed / 150000) % 2 ? -TURN_DUTY : TURN_DUTY;
        break;
    }
    if (done && s->action != IDLE_PAUSE) {
        *speed = *turn = 0;
        begin(s, IDLE_PAUSE, now, yaw_deg);
    }
}

const char *idle_name(idle_action_t action)
{
    static const char *const names[] = {"pause", "roll", "turn", "wiggle"};
    return names[action];
}

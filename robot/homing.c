#include "homing.h"

#include <math.h>
#include "config.h"

#define DEG_PER_RAD 57.29578f

void homing_track(homing_t *h, float position, float yaw_deg)
{
    if (!h->tracking) {
        h->tracking = true;
        h->x = h->y = 0;
        h->last_position = position;
        return;
    }
    // Each step's wheel travel, along the heading the robot faces now.
    const float moved = position - h->last_position, heading = yaw_deg / DEG_PER_RAD;
    h->x += moved * cosf(heading);
    h->y += moved * sinf(heading);
    h->last_position = position;
}

float homing_distance(const homing_t *h)
{
    return hypotf(h->x, h->y);
}

// Degrees to turn to face home: positive means yaw must increase.
static float heading_error(const homing_t *h, float yaw_deg)
{
    const float bearing = atan2f(-h->y, -h->x) * DEG_PER_RAD;
    return remainderf(bearing - yaw_deg, 360.0f);
}

static void begin_turn(homing_t *h, float yaw_deg)
{
    h->phase = HOMING_TURN;
    h->side = heading_error(h, yaw_deg) >= 0 ? 1.0f : -1.0f;
    h->learn_duty = 0;
}

void homing_start(homing_t *h, uint32_t now, float yaw_deg)
{
    h->start_us = now;
    if (!h->turn_sign) h->turn_sign = 1;  // A guess until the first turn shows it.
    if (homing_distance(h) < HOMING_ARRIVE_COUNTS) h->phase = HOMING_ARRIVED;
    else begin_turn(h, yaw_deg);
}

bool homing_active(const homing_t *h)
{
    return h->phase == HOMING_TURN || h->phase == HOMING_DRIVE;
}

void homing_step(homing_t *h, uint32_t now, float yaw_deg, float *speed, float *turn)
{
    *speed = *turn = 0;
    if (!homing_active(h)) return;
    const float distance = homing_distance(h), error = heading_error(h, yaw_deg);
    if (distance < HOMING_ARRIVE_COUNTS) {
        h->phase = HOMING_ARRIVED;
        return;
    }
    if (now - h->start_us > HOMING_TIMEOUT_MS * 1000u) {
        h->phase = HOMING_GAVE_UP;
        return;
    }
    if (h->phase == HOMING_TURN) {
        // Keep the turn's direction while home is nearly behind: there the
        // error flips between +180 and -180, and following it would wiggle.
        if (fabsf(error) < 150.0f) h->side = error >= 0 ? 1.0f : -1.0f;
        // Which way a positive turn duty moves yaw depends on how the IMU is
        // mounted. Learn it once from the yaw itself: after 10 deg of turning,
        // compare the way yaw moved with the way the duty pushed.
        if (!h->sign_known && h->learn_duty != 0) {
            const float moved = remainderf(yaw_deg - h->learn_yaw, 360.0f);
            if (fabsf(moved) > 10.0f) {
                h->turn_sign = (moved > 0) == (h->learn_duty > 0) ? 1.0f : -1.0f;
                h->sign_known = true;
            }
        }
        if (fabsf(error) < HOMING_FACE_DEG) {
            h->phase = HOMING_DRIVE;
        } else {
            // Full speed while far off, gentler for the last 30 deg.
            *turn = h->side * h->turn_sign * (fabsf(error) > 30 ? SPIN_TURN_DUTY : TURN_DUTY);
            if (!h->sign_known && h->learn_duty == 0) {
                h->learn_yaw = yaw_deg;
                h->learn_duty = *turn > 0 ? 1.0f : -1.0f;
            }
        }
        return;
    }
    // Driving: overshot or knocked off course by more than 45 deg, turn again.
    if (fabsf(error) > 45.0f) {
        begin_turn(h, yaw_deg);
        return;
    }
    *speed = fminf(HOMING_SPEED_CPS, 2.0f * distance);  // Slow down for the last few cm.
    *turn = fminf(fmaxf(HOMING_STEER * error * h->turn_sign, -TURN_DUTY), TURN_DUTY);
}

const char *homing_name(homing_phase_t phase)
{
    static const char *const names[] = {"off", "turning to face home", "driving home",
                                        "home", "gave up (timeout)"};
    return names[phase];
}

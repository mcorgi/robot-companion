#pragma once

#include <stdbool.h>
#include <stdint.h>

// "Come back": dead-reckons the robot's position from home (where it was
// armed, or the last "home" command) using the filter's wheel travel and IMU
// yaw. On request it turns in place until its front points at home, then
// drives there, steering toward it and slowing as it arrives.
typedef enum { HOMING_OFF, HOMING_TURN, HOMING_DRIVE, HOMING_ARRIVED, HOMING_GAVE_UP } homing_phase_t;

typedef struct {
    bool tracking;              // False: the next update makes this spot home.
    float x, y, last_position;  // Counts from home.
    homing_phase_t phase;
    uint32_t start_us;
    float turn_sign;            // Yaw change per positive turn duty: +1 or -1 (0 = not yet known).
    bool sign_known;
    float learn_yaw;            // Yaw when the learning turn began.
    float learn_duty;           // Sign of the duty that turn applied (0 = not started).
    float side;                 // Which way this turn goes (+1: raise yaw), kept near 180 deg.
} homing_t;

// Every balance step: advance the position estimate.
void homing_track(homing_t *h, float position, float yaw_deg);
void homing_start(homing_t *h, uint32_t now, float yaw_deg);
// While active: sets the speed (counts/s) and turn duty to request.
void homing_step(homing_t *h, uint32_t now, float yaw_deg, float *speed, float *turn);
bool homing_active(const homing_t *h);
float homing_distance(const homing_t *h);  // Counts from home.
const char *homing_name(homing_phase_t phase);

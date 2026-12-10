#pragma once

#include <stdbool.h>

typedef struct {
    // Kalman filter: ground position (counts) and speed (counts/s).
    bool started;
    float position, velocity, p[2][2];
    // Motion: smoothed speed reference and the path it traces.
    float speed_ref, accel_ref, position_target;
    float speed_i, angle_i;
    float held_lean;  // Speed loop lean, frozen while a bow plays.
    float target_pitch, duty, left, right;
} balance_t;

// ground_counts: mean wheel count, corrected for body tilt (see main.c).
// accel: forward acceleration from the IMU, counts/s^2 (0 if unavailable).
// speed_request: wanted speed in counts/s; 0 holds position if the
// position gain is on. max_accel: ramp limit in counts/s^2 (0 = macc).
void balance_step(balance_t *b, float dt, float ground_counts, float accel, float pitch,
                  float rate, float speed_request, float max_accel, float turn, float bow);

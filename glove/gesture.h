#ifndef GLOVE_GESTURE_H
#define GLOVE_GESTURE_H

#include <stdbool.h>

#include "imu.h"

// Tracks hand orientation. Gesture recognition will be added here later.

typedef struct {
    bool calibrated;                      // Gyro offset measured (first second after boot).
    float roll_deg, pitch_deg, yaw_deg;   // Yaw is gyro-only and drifts slowly.
    float gyro_dps[3];                    // Offset-corrected rotation rates.
} motion_t;

void gesture_reset(motion_t *m);
void gesture_update(motion_t *m, const imu_sample_t *sample);

#endif

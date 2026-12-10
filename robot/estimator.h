#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch, roll, yaw;   // Degrees, from the BNO085 game rotation vector.
    float pitch_rate;         // Degrees/second, from the BNO085 gyroscope.
    uint32_t received_us;     // When the last orientation arrived.
    uint32_t rate_us;         // When the last gyro reading arrived.
    float accel_forward;      // m/s^2 along the robot's forward axis, gravity removed.
    float accel_magnitude_sq; // All three axes, for the face's push/lift reaction.
    uint32_t accel_us;        // When the last acceleration arrived.
    bool valid;
} attitude_t;

bool estimator_start(void);
// False asks the caller to restart the IMU once the motors are disarmed.
bool estimator_poll(attitude_t *attitude);

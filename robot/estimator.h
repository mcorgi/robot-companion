#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch, roll, yaw;   // Degrees, from the BNO085 game rotation vector.
    float pitch_rate;         // Degrees/second, from the BNO085 gyroscope.
    uint32_t received_us;     // When the last orientation arrived.
    uint32_t rate_us;         // When the last gyro reading arrived.
    bool valid;
} attitude_t;

bool estimator_start(void);
// False asks the caller to restart the IMU once the motors are disarmed.
bool estimator_poll(attitude_t *attitude);

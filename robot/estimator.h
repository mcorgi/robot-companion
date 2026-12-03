#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch, roll, yaw, pitch_rate;
    uint32_t received_us;
    bool valid;
} attitude_t;

bool estimator_start(void);
// False asks the caller to restart the IMU once the motors are disarmed.
bool estimator_poll(attitude_t *attitude);

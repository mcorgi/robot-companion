#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch, roll, yaw, pitch_rate;
    uint32_t received_us;
    bool valid;
} attitude_t;

void imu_init(void);
void imu_poll(attitude_t *attitude);

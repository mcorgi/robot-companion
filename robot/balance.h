#pragma once

#include <stdbool.h>

typedef struct {
    float velocity, position_error, speed_i, angle_i;
    float target_pitch, duty, left, right;
} balance_t;

void balance_step(balance_t *b, float dt, float wheel_delta, float pitch,
                  float rate, bool hold, float speed_command, float turn, float bow);

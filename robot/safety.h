#pragma once

#include "estimator.h"

typedef enum { WAIT_UPRIGHT, BALANCING, FALLEN, IMU_LOST, LOOP_FAULT } robot_state_t;
typedef struct {
    robot_state_t state;
    uint32_t upright_since;
    bool timing_upright;
} safety_t;

void safety_step(safety_t *s, uint32_t now, bool fresh, const attitude_t *a,
                 bool wheels_still, bool loop_late);

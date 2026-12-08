#pragma once

#include "estimator.h"

typedef enum { WAIT_UPRIGHT, BALANCING, FALLEN, IMU_LOST, LOOP_FAULT } robot_state_t;
typedef struct {
    robot_state_t state;
    bool arm_requested;   // Set by a glove button press. Motors stay off until then.
    uint32_t upright_since;
    bool timing_upright;
} safety_t;

// arm_press is true on the tick an arm request arrives (glove button or USB
// "arm"); it also clears FALLEN. disarm stops the motors and drops the request.
void safety_step(safety_t *s, uint32_t now, bool fresh, const attitude_t *a,
                 bool wheels_still, bool loop_late, bool arm_press, bool disarm);

#include "safety.h"

#include <math.h>
#include "config.h"
#include "tuning.h"

void safety_step(safety_t *s, uint32_t now, bool fresh, const attitude_t *a,
                 bool wheels_still, bool loop_late, bool arm_press, bool disarm)
{
    if (disarm && (s->state == BALANCING || s->state == WAIT_UPRIGHT)) {
        s->state = WAIT_UPRIGHT;
        s->arm_requested = false;
        s->timing_upright = false;
        return;
    }
    // After a fall, a new arm request starts over: hold it upright again.
    if (arm_press && s->state == FALLEN) s->state = WAIT_UPRIGHT;

    if (s->state == BALANCING) {
        if (loop_late) s->state = LOOP_FAULT;
        else if (!fresh) s->state = IMU_LOST;
        else if (fabsf(a->pitch) > 32 || fabsf(a->roll) > 32) s->state = FALLEN;
    } else if (s->state == WAIT_UPRIGHT) {
        // Never arm on power-up alone: an arm request must come first, so
        // connecting the battery cannot start the wheels.
        if (arm_press) s->arm_requested = true;
        if (!s->arm_requested || !fresh || loop_late || !wheels_still ||
            fabsf(a->pitch - tuning.trim_deg) > 5 || fabsf(a->roll) > 6 ||
            fabsf(a->pitch_rate) > 8) {
            s->timing_upright = false;
        } else if (!s->timing_upright) {
            s->upright_since = now;
            s->timing_upright = true;
        } else if (now - s->upright_since >= 2000000) {
            s->state = BALANCING;
        }
    }
}

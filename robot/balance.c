#include "balance.h"

#include <math.h>
#include "config.h"

static float limit(float value, float maximum)
{
    return fminf(fmaxf(value, -maximum), maximum);
}

// Accumulate in output units. Reject integration that drives past the limit.
static float with_integral(float base, float *integral, float increment, float max)
{
    float candidate = limit(*integral + increment, max);
    float result = base + candidate;
    if (fabsf(result) <= max || result * increment < 0) *integral = candidate;
    return limit(base + *integral, max);
}

void balance_step(balance_t *b, float dt, float wheel_delta, float pitch,
                  float rate, bool hold, float speed_command, float turn, float bow)
{
    b->velocity += dt / (0.06f + dt) * (wheel_delta / dt - b->velocity);
    if (hold) {
        b->position_error -= wheel_delta;
        speed_command = limit(POSITION_KP * b->position_error, MAX_SPEED_CPS);
    } else {
        b->position_error = 0;
    }

    float speed_error = speed_command - b->velocity;
    float lean = with_integral(SPEED_KP * speed_error, &b->speed_i,
                               SPEED_KI * speed_error * dt, MAX_LEAN_DEG);
    b->target_pitch = UPRIGHT_TRIM_DEG + limit(lean + bow, MAX_LEAN_DEG);
    // Positive forward lean requires the wheels to catch up underneath it.
    float error = pitch - b->target_pitch;
    b->duty = with_integral(ANGLE_KP * error + ANGLE_KD * rate, &b->angle_i,
                            ANGLE_KI * error * dt, MAX_DUTY);
    turn = limit(turn, MAX_DUTY - fabsf(b->duty));
    b->left = b->duty + turn;
    b->right = b->duty - turn;
}

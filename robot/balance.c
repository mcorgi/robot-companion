#include "balance.h"

#include <math.h>
#include "config.h"
#include "tuning.h"

// Every 5 ms:
//   Kalman filter: IMU forward acceleration predicts position and speed; the
//                  tilt-corrected wheel encoders correct them.
//   path:          the requested speed is ramped smoothly (at most `macc`) and
//                  integrated into a target position.
//   position P:    pulls the robot onto that path (or onto its spot when the
//                  request is 0) -> speed command.
//   speed PI:      speed error -> target lean (lean forward to speed up),
//                  plus the lean the ramp's acceleration needs.
//   angle PID:     lean error -> wheel duty (pitch from the BNO085's fused
//                  game rotation vector, rate from its gyro).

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

// The motors don't turn below about 0.16 duty (see the duty sweep). Add a
// friction offset so small corrections move the wheels, ramped in over the
// first 0.02 of duty so the output doesn't chatter around zero.
static float compensate(float duty, float deadband, float max)
{
    float ramp = fminf(fabsf(duty) / 0.02f, 1.0f);
    return limit(duty + copysignf(deadband * ramp, duty), max);
}

// Two-state Kalman filter (position, velocity) with acceleration as input.
// Process noise: kf_accel_noise (m/s^2, scaled to counts); measurement noise:
// kf_encoder_noise (counts).
static void kalman_step(balance_t *b, float dt, float z, float accel)
{
    if (!b->started) {
        b->position = z;
        b->position_target = z;  // Hold the location where balancing starts.
        b->velocity = 0;
        b->p[0][0] = 4.0f, b->p[0][1] = b->p[1][0] = 0, b->p[1][1] = 1e4f;
        b->started = true;
        return;
    }
    // Predict.
    b->position += b->velocity * dt + 0.5f * accel * dt * dt;
    b->velocity += accel * dt;
    const float q = tuning.kf_accel_noise * COUNTS_PER_METER;
    const float q2 = q * q, dt2 = dt * dt;
    const float p00 = b->p[0][0] + dt * (b->p[1][0] + b->p[0][1]) + dt2 * b->p[1][1] + q2 * dt2 * dt2 / 4;
    const float p01 = b->p[0][1] + dt * b->p[1][1] + q2 * dt2 * dt / 2;
    const float p11 = b->p[1][1] + q2 * dt2;
    // Correct with the encoders.
    const float r = tuning.kf_encoder_noise * tuning.kf_encoder_noise;
    const float s = p00 + r;
    const float k0 = p00 / s, k1 = p01 / s;
    const float innovation = z - b->position;
    b->position += k0 * innovation;
    b->velocity += k1 * innovation;
    b->p[0][0] = (1 - k0) * p00;
    b->p[0][1] = b->p[1][0] = (1 - k0) * p01;
    b->p[1][1] = p11 - k1 * p01;
}

void balance_step(balance_t *b, float dt, float ground_counts, float accel, float pitch,
                  float rate, float speed_request, float max_accel, float turn, float bow)
{
    const float max_duty = tuning.max_duty, max_lean = tuning.max_lean_deg;
    kalman_step(b, dt, ground_counts, accel);

    // Smooth ramp toward the requested speed: the acceleration grows with the
    // speed gap (up to the ramp limit, macc by default), and itself changes at
    // most that limit per MOVE_JERK_S.
    // A full-macc ramp made the lean below jump ~2 deg whenever the request
    // wobbled (glove tilt is never steady), which rocked the robot at high macc.
    const float accel_limit = max_accel > 0 ? max_accel : tuning.move_accel;
    const float wanted = limit((speed_request - b->speed_ref) * MOVE_RESPONSE_PER_S, accel_limit);
    b->accel_ref += limit(wanted - b->accel_ref, accel_limit / MOVE_JERK_S * dt);
    b->speed_ref += b->accel_ref * dt;
    // Accelerating at a needs the body leaned so that tan(lean) = a / g; lean
    // ahead of time instead of waiting for the speed loop to fall behind.
    const float accel_lean = atanf(b->accel_ref / COUNTS_PER_METER / 9.81f) * 57.29578f;
    const float kp = tuning.still ? tuning.still_position_kp : tuning.position_kp;
    if (kp > 0) {
        b->position_target += b->speed_ref * dt;
        // Don't let a blocked or pushed robot build up a huge catch-up.
        const float reach = MAX_SPEED_CPS / kp;
        b->position_target = b->position + limit(b->position_target - b->position, reach);
    } else {
        b->position_target = b->position;  // Wander: follow speed only.
    }
    const float speed_command =
        b->speed_ref + limit(kp * (b->position_target - b->position), MAX_SPEED_CPS);

    // During a bow the speed loop holds its lean: otherwise it leans back as
    // soon as the bow starts rolling, cancelling it. The bow brakes itself.
    if (bow == 0) {
        const float speed_error = speed_command - b->velocity;
        b->held_lean = with_integral(tuning.speed_kp * speed_error, &b->speed_i,
                                     tuning.speed_ki * speed_error * dt, max_lean);
    }
    const float lean = b->held_lean;
    // The bow goes outside the lean limit, so a bow bigger than `lean` still shows.
    b->target_pitch = tuning.trim_deg + limit(lean + accel_lean, max_lean) + limit(bow, BOW_MAX_DEG);
    // Positive forward lean requires the wheels to catch up underneath it.
    float error = pitch - b->target_pitch;
    b->duty = with_integral(tuning.angle_kp * error + tuning.angle_kd * rate, &b->angle_i,
                            tuning.angle_ki * error * dt, max_duty);
    // A spinning motor pushes back in proportion to its speed, so holding a
    // speed takes duty. Supply it, so the angle loop's duty goes into tilting:
    //  - For a drive, from the commanded (ramped) speed. Without it the robot
    //    had to tilt about 3 deg past its target to get that duty and overshot
    //    a 750 counts/s drive to 1040. Taken from the measured speed instead,
    //    it cancelled the push-back's damping and the drive rocked.
    //  - For a push that runs more than SPEED_FF_FROM_CPS faster than asked,
    //    from the excess; without it a fast forward roll can't lean back.
    //    Below the threshold the push-back is left alone: it damps the rocking
    //    at rest, and cancelling it there sets off a 3 Hz oscillation.
    const float runaway = b->velocity - b->speed_ref;
    const float fast = fmaxf(fabsf(runaway) - SPEED_FF_FROM_CPS, 0.0f);
    b->duty = limit(b->duty + tuning.speed_ff * (b->speed_ref + copysignf(fast, runaway)),
                    max_duty);
    turn = limit(turn, max_duty - fabsf(b->duty));
    b->left = compensate(b->duty + turn, tuning.deadband, max_duty);
    b->right = compensate(b->duty - turn, tuning.deadband, max_duty);
}

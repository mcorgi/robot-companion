// Output-shaft angle hold for the left motor: 0 deg is the position at power-up.
// Cycles 90 -> 270 -> 90 ..., holding each target for HOLD_MS, using PD control
// plus a friction offset (the sweep showed no motion below ~0.16 duty).
// Prints at 10 Hz and reports each settle time. Unplugging USB stops the motor.
#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"

#define KP 0.02f         // duty per degree of error
#define KD 0.0004f       // duty per deg/s of shaft speed
#define FRICTION 0.15f   // duty added in the direction of the error
#define TOLERANCE 1.5f   // deg; inside this the motor brakes instead of hunting
#define DUTY_LIMIT 0.5f
#define BACK_EMF 3200.0f  // deg/s per unit duty, from the duty sweep
enum { PERIOD_US = 1000, HOLD_MS = 3000, PRINT_MS = 100 };

static const float targets[] = {90.0f, 270.0f};

int main(void)
{
    stdio_init_all();
    encoder_init();
    motor_init();
    motor_drive(0, 0);
    while (!stdio_usb_connected()) sleep_ms(50);
    printf("Position hold: 0 deg = current shaft position. Kp %.3f Kd %.4f\n", KP, KD);

    const float deg_per_count = 360.0f / COUNTS_PER_WHEEL_TURN;
    int32_t zero = encoder_counts().left, last_count = zero;
    float speed = 0;  // deg/s, low-pass filtered
    unsigned step = 0;
    uint32_t step_start = time_us_32(), last_print = step_start;
    bool settled = false;
    absolute_time_t next = get_absolute_time();

    for (;;) {
        next = delayed_by_us(next, PERIOD_US);
        sleep_until(next);
        if (!stdio_usb_connected()) {
            motor_drive(0, 0);
            while (!stdio_usb_connected()) sleep_ms(50);
            next = get_absolute_time();
        }

        uint32_t now = time_us_32();
        if (now - step_start >= HOLD_MS * 1000u) {
            step = (step + 1) % 2;
            step_start = now;
            settled = false;
            printf(">> target %.0f deg\n", targets[step]);
        }

        int32_t count = encoder_counts().left;
        float angle = (count - zero) * deg_per_count;
        float raw_speed = (count - last_count) * deg_per_count * (1e6f / PERIOD_US);
        speed += 0.1f * (raw_speed - speed);
        last_count = count;

        float error = targets[step] - angle;
        float duty = 0;
        if (fabsf(error) > TOLERANCE) {
            duty = KP * error - KD * speed + copysignf(FRICTION, error);
            // Motor current follows duty minus back-EMF. Keep that within
            // DUTY_LIMIT, so braking against the motion never draws more than
            // a start from rest at DUTY_LIMIT.
            float emf = speed / BACK_EMF;
            duty = fmaxf(emf - DUTY_LIMIT, fminf(emf + DUTY_LIMIT, duty));
            duty = fmaxf(-DUTY_LIMIT, fminf(DUTY_LIMIT, duty));
        } else if (!settled && fabsf(speed) < 20.0f) {
            settled = true;
            printf("settled at %.1f deg in %lu ms\n", angle,
                   (unsigned long)((now - step_start) / 1000));
        }
        motor_drive(duty, 0);

        if (now - last_print >= PRINT_MS * 1000u) {
            printf("target %5.0f | angle %7.1f | error %6.1f | speed %7.0f deg/s | duty %+.2f\n",
                   targets[step], angle, error, speed, duty);
            last_print = now;
        }
    }
}

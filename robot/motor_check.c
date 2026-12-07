// Bench check for the wheel encoders and the L298N motor outputs.
// Motors start stopped, so the encoders can be checked by hand first.
// Keys (serial monitor): l/L left fwd/rev, r/R right fwd/rev, b/B both fwd/rev,
// + and - change duty, z zeroes counts, space or s stops. A drive command stops
// by itself after RUN_MS, and the motors stop whenever USB disconnects.
#include <stdio.h>

#include "pico/stdlib.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"

enum { RUN_MS = 3000, PRINT_MS = 200 };
#define DUTY_STEP 0.05f

static void print_help(float duty)
{
    printf("\nMotor check. Duty %.2f (capped at MAX_DUTY %.2f)\n"
           "  l/L left fwd/rev   r/R right fwd/rev   b/B both fwd/rev\n"
           "  +/- duty   z zero counts   space or s stop   h help\n"
           "Motors are stopped. Turn each wheel by hand to check its encoder.\n\n",
           duty, MAX_DUTY);
}

int main(void)
{
    stdio_init_all();
    encoder_init();
    motor_init();
    motor_drive(0, 0);

    while (!stdio_usb_connected()) sleep_ms(50);
    float duty = 0.25f, left = 0, right = 0;
    print_help(duty);

    wheel_counts_t zero = encoder_counts(), last = {0, 0};
    absolute_time_t stop_at = nil_time;
    uint32_t last_print = time_us_32();

    for (;;) {
        if (!stdio_usb_connected()) {
            motor_drive(0, 0);
            left = right = 0;
            while (!stdio_usb_connected()) sleep_ms(50);
            print_help(duty);
        }

        int key = getchar_timeout_us(0);
        // The serial monitor sends a line ending after each message; it must
        // not count as a stop key.
        if (key == '\r' || key == '\n') key = PICO_ERROR_TIMEOUT;
        if (key != PICO_ERROR_TIMEOUT) {
            float l = 0, r = 0;
            bool drive = true;
            switch (key) {
            case 'l': l = 1; break;
            case 'L': l = -1; break;
            case 'r': r = 1; break;
            case 'R': r = -1; break;
            case 'b': l = r = 1; break;
            case 'B': l = r = -1; break;
            case '+': case '=':
                duty = duty + DUTY_STEP > 1.0f ? 1.0f : duty + DUTY_STEP;
                printf("duty %.2f\n", duty);
                drive = false;
                break;
            case '-':
                duty = duty - DUTY_STEP < 0.0f ? 0.0f : duty - DUTY_STEP;
                printf("duty %.2f\n", duty);
                drive = false;
                break;
            case 'z':
                zero = encoder_counts();
                last = (wheel_counts_t){0, 0};
                puts("counts zeroed");
                drive = false;
                break;
            case 'h': case '?': print_help(duty); drive = false; break;
            default: break;  // space, s and anything else: stop.
            }
            printf("key '%c'\n", key);
            if (drive) {
                left = l * duty;
                right = r * duty;
                motor_drive(left, right);
                stop_at = make_timeout_time_ms(RUN_MS);
                printf(">> drive left %+.2f right %+.2f\n", left, right);
            }
        }

        if ((left != 0 || right != 0) && time_reached(stop_at)) {
            left = right = 0;
            motor_drive(0, 0);
            puts(">> stopped (timeout)");
        }

        uint32_t now = time_us_32();
        if (now - last_print >= PRINT_MS * 1000u) {
            float dt = (now - last_print) / 1e6f;
            wheel_counts_t raw = encoder_counts();
            wheel_counts_t c = {raw.left - zero.left, raw.right - zero.right};
            printf("L %7ld (%6.2f wheel turns, %6.0f c/s) | R %7ld (%6.2f wheel turns, %6.0f c/s) | "
                   "duty L %+.2f R %+.2f\n",
                   (long)c.left, c.left / COUNTS_PER_WHEEL_TURN, (c.left - last.left) / dt,
                   (long)c.right, c.right / COUNTS_PER_WHEEL_TURN, (c.right - last.right) / dt,
                   left, right);
            last = c;
            last_print = now;
        }
        sleep_ms(1);
    }
}

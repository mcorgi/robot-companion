// Open-loop duty sweep: measures steady wheel speed at each duty, both
// directions, one motor at a time, and prints CSV plus a straight-line fit.
// Needs no typing. Runs once after the serial monitor connects; restart the
// Pico to run it again. WHEELS OFF THE GROUND: this goes to full duty.
// Built with MAX_DUTY=1.0 (see CMakeLists.txt) so the whole range is reachable.
#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"

#define DUTY_STEP 0.05f
#define STEPS 20                     // 0.05 .. 1.00
enum { SETTLE_MS = 1000, MEASURE_MS = 1000, RAMP_MS = 60, START_DELAY_S = 5 };

static int32_t wheel_count(int wheel)
{
    wheel_counts_t c = encoder_counts();
    return wheel ? c.right : c.left;
}

static void drive(int wheel, float duty)
{
    if (!stdio_usb_connected()) {  // Unplugging USB aborts the test.
        motor_drive(0, 0);
        for (;;) sleep_ms(1000);
    }
    motor_drive(wheel ? 0 : duty, wheel ? duty : 0);
}

// Slew gradually so the motor never sees a full-voltage step or reversal.
static void ramp(int wheel, float from, float to)
{
    int n = (int)(fabsf(to - from) / DUTY_STEP + 0.5f);
    for (int i = 1; i <= n; ++i) {
        drive(wheel, from + (to - from) * i / n);
        sleep_ms(RAMP_MS);
    }
    drive(wheel, to);
}

static float measure_cps(int wheel)
{
    int32_t c0 = wheel_count(wheel);
    uint64_t t0 = time_us_64();
    sleep_ms(MEASURE_MS);
    int32_t c1 = wheel_count(wheel);
    return (c1 - c0) / ((time_us_64() - t0) / 1e6f);
}

// Returns false if the wheel never turned (motor or encoder not connected).
static bool sweep(int wheel, float sign)
{
    const char *name = wheel ? "right" : "left";
    float duty[STEPS], cps[STEPS];
    float prev = 0;
    for (int i = 0; i < STEPS; ++i) {
        duty[i] = sign * DUTY_STEP * (i + 1);
        ramp(wheel, prev, duty[i]);
        prev = duty[i];
        sleep_ms(SETTLE_MS);
        cps[i] = measure_cps(wheel);
        printf("%s,%+.2f,%.0f,%.0f,%.1f\n", name, duty[i], cps[i],
               cps[i] / COUNTS_PER_MOTOR_TURN * 60.0f, cps[i] / COUNTS_PER_WHEEL_TURN * 60.0f);
        if (fabsf(duty[i]) >= 0.5f && fabsf(cps[i]) < 20.0f) {
            ramp(wheel, prev, 0);
            printf("# %s: no encoder movement at duty %+.2f. Not connected? Skipping.\n",
                   name, duty[i]);
            return false;
        }
    }
    ramp(wheel, prev, 0);
    sleep_ms(1500);  // Let it coast to a stop before the next run.

    // Least-squares fit of speed vs duty over the points where it turned.
    float n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, start = NAN;
    for (int i = 0; i < STEPS; ++i) {
        if (fabsf(cps[i]) < 20.0f) continue;  // Below the starting duty.
        if (isnan(start)) start = duty[i];
        n += 1; sx += duty[i]; sy += cps[i];
        sxx += duty[i] * duty[i]; sxy += duty[i] * cps[i]; syy += cps[i] * cps[i];
    }
    if (n < 3) {
        printf("# %s %s: moved at fewer than 3 duties, no fit. Check wiring/supply.\n",
               name, sign > 0 ? "fwd" : "rev");
        return true;
    }
    float slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    float icpt = (sy - slope * sx) / n;
    float r = (n * sxy - sx * sy) / sqrtf((n * sxx - sx * sx) * (n * syy - sy * sy));
    printf("# %s %s: starts at duty %+.2f | fit cps = %.0f*duty %+.0f | R^2 = %.4f | "
           "deadband ~ %+.2f\n",
           name, sign > 0 ? "fwd" : "rev", start, slope, icpt, r * r, -icpt / slope);
    return true;
}

int main(void)
{
    stdio_init_all();
    encoder_init();
    motor_init();
    motor_drive(0, 0);

    while (!stdio_usb_connected()) sleep_ms(50);
    for (int s = START_DELAY_S; s > 0; --s) {
        printf("Motor sweep to FULL duty starts in %d s. Wheels off the ground.\n", s);
        sleep_ms(1000);
    }
    puts("wheel,duty,counts_per_s,motor_rpm,wheel_rpm");
    for (int wheel = 0; wheel < 2; ++wheel) {
        if (sweep(wheel, +1)) sweep(wheel, -1);
    }
    motor_drive(0, 0);
    puts("# Done. Motors off. Restart the Pico to run again.");
    for (;;) sleep_ms(1000);
}

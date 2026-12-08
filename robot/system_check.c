// Combined bring-up check, built as three images by CHECK_STAGE:
//   1: IMU + ToF
//   2: IMU + ToF + OLED (gaze follows roll, eye height follows range)
//   3: all of the above + both motors and encoders (tilt drive, wheels up)
// Prints at 5 Hz. Each sensor retries on its own, so one failure doesn't
// hide the others.
#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "config.h"
#include "distance.h"
#include "imu.h"
#if CHECK_STAGE >= 2
#include "eyes.h"
#include "display.h"
#endif
#if CHECK_STAGE >= 3
#include "encoder.h"
#include "motor.h"

// Tilt drive: wheels follow pitch, like the balance loop would. Wheels off
// the ground. Send 'g' to enable, space to stop.
#define TILT_GAIN 0.02f    // duty per degree of pitch
#define TILT_DEADBAND 3.0f // deg
#define TILT_MAX_DUTY 0.3f
#endif

static float clampf(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }

static bool imu_start(void)
{
    imu_status_t status = imu_init();
    if (status != IMU_OK) {
        printf("IMU: %s\n", imu_status_name(status));
        return false;
    }
    return imu_enable_report(IMU_REPORT_GAME_ROTATION_VECTOR, 10000);
}

int main(void)
{
    stdio_init_all();
#if CHECK_STAGE >= 3
    motor_init();
    motor_drive(0, 0);
    encoder_init();
#endif
#if CHECK_STAGE >= 2
    display_init();
    eyes_status(8, 0);
#endif
    while (!stdio_usb_connected()) sleep_ms(50);
    printf("System check stage %d\n", CHECK_STAGE);
#if CHECK_STAGE >= 3
    puts("Wheels off the ground. 'g' = tilt drive on, space = stop.");
#endif

    bool imu_ok = false, ranging = false;
    imu_data_t data = {0};
    float roll = NAN, pitch = NAN, yaw = NAN;
    int mm = -1;  // -1 = no reading, 0 = out of range
    uint32_t imu_us = 0, range_us = 0, last_print = 0, last_frame = 0;
    absolute_time_t imu_retry = get_absolute_time(), range_retry = imu_retry;
#if CHECK_STAGE >= 3
    bool drive = false;
#endif

    for (;;) {
        uint32_t now = time_us_32();

        if (!imu_ok && time_reached(imu_retry)) {
            imu_ok = imu_start();
            imu_us = now;
            imu_retry = make_timeout_time_ms(2000);
        }
        if (imu_ok) {
            int result = imu_poll(&data);
            if (result < 0 || imu_was_reset() || now - imu_us > 500000) {
                puts("IMU: lost, restarting");
                imu_ok = false;
                roll = pitch = yaw = NAN;
            } else if (data.updated & (1u << IMU_REPORT_GAME_ROTATION_VECTOR)) {
                imu_quat_to_euler_deg(&data.game_rotation, &roll, &pitch, &yaw);
                pitch *= IMU_PITCH_SIGN;
                data.updated = 0;
                imu_us = now;
            }
        }

        if (!ranging && time_reached(range_retry)) {
            distance_status_t status = distance_init();
            ranging = status == DISTANCE_OK && distance_start_continuous(0);
            if (!ranging) printf("ToF: %s\n", distance_status_name(status));
            range_us = now;
            range_retry = make_timeout_time_ms(2000);
        }
        if (ranging) {
            distance_reading_t reading;
            if (now - range_us > 500000) {
                puts("ToF: lost, restarting");
                ranging = false;
                mm = -1;
            } else if (distance_poll(&reading)) {
                mm = distance_reading_valid(&reading) ? reading.mm : 0;
                range_us = now;
            }
        }

#if CHECK_STAGE >= 3
        int key = getchar_timeout_us(0);
        if (key == 'g') drive = true;
        else if (key == ' ' || key == 's') drive = false;

        float duty = 0;
        if (drive && imu_ok && !isnan(pitch) && fabsf(pitch) > TILT_DEADBAND) {
            duty = clampf(TILT_GAIN * (pitch - copysignf(TILT_DEADBAND, pitch)),
                          -TILT_MAX_DUTY, TILT_MAX_DUTY);
        }
        if (!stdio_usb_connected()) drive = false, duty = 0;
        motor_drive(duty, duty);
#endif

#if CHECK_STAGE >= 2
        if (now - last_frame >= 100000) {
            // Closer hand = wider eyes. No range = slits.
            int height = mm > 0 ? (int)clampf(40.0f - (mm - 50) * 36.0f / 350.0f, 4, 40) : 2;
            int gaze = isnan(roll) ? 0 : (int)clampf(roll / 2.0f, -12, 12);
            eyes_status(height, gaze);
            last_frame = now;
        }
#endif

        if (now - last_print >= 200000) {
            printf("roll %6.1f pitch %6.1f yaw %6.1f | range ", roll, pitch, yaw);
            if (mm > 0) printf("%4d mm", mm);
            else printf(mm == 0 ? "  far  " : "  --   ");
#if CHECK_STAGE >= 3
            wheel_counts_t c = encoder_counts();
            printf(" | L %6ld R %6ld | duty %+.2f%s", (long)c.left, (long)c.right, duty,
                   drive ? "" : " (off)");
#endif
            putchar('\n');
            last_print = now;
        }
        sleep_us(500);
    }
}

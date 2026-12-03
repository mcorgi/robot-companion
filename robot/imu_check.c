#include <stdio.h>

#include "pico/stdlib.h"
#include "imu.h"

static bool start_reports(void)
{
    imu_status_t status = imu_init();
    printf("Init: %s\n", imu_status_name(status));
    if (status != IMU_OK) return false;

    const imu_product_id_t *ids;
    size_t count = imu_product_ids(&ids);
    for (size_t i = 0; i < count; ++i) {
        printf("Part %lu: version %u.%u.%u build %lu\n", (unsigned long)ids[i].part_number,
               ids[i].version_major, ids[i].version_minor, ids[i].version_patch,
               (unsigned long)ids[i].build);
    }
    return imu_enable_report(IMU_REPORT_GAME_ROTATION_VECTOR, 10000) &&
           imu_enable_report(IMU_REPORT_GYROSCOPE, 10000) &&
           imu_enable_report(IMU_REPORT_ACCELEROMETER, 10000);
}

int main(void)
{
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(50);
    for (;;) {
        if (!start_reports()) {
            puts("Check SPI wiring, P1 to 3V3, and INT/RST/WAKE. Retrying.");
            sleep_ms(2000);
            continue;
        }
        puts("Reports enabled at 100 Hz");
        imu_data_t data = {0};
        uint32_t last_print = time_us_32(), last_report = last_print;
        for (;;) {
            int result = imu_poll(&data);
            if (imu_was_reset() || result < 0) break;
            uint32_t now = time_us_32();
            if (result > 0) last_report = now;
            if (now - last_report >= 1000000) {
                puts("No reports for 1 s. Check INT and MISO wiring.");
                break;
            }
            if (now - last_print >= 100000 && data.updated) {
                float roll, pitch, yaw;
                imu_quat_to_euler_deg(&data.game_rotation, &roll, &pitch, &yaw);
                printf("roll %.2f pitch %.2f yaw %.2f deg | gyro %.2f %.2f %.2f rad/s | "
                       "accel %.2f %.2f %.2f m/s^2\n", roll, pitch, yaw,
                       data.gyro.x, data.gyro.y, data.gyro.z, data.accel.x, data.accel.y, data.accel.z);
                data.updated = 0;
                last_print = now;
            }
            sleep_ms(1);
        }
    }
}

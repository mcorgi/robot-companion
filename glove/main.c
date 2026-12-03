// Glove firmware: reads the MPU6050 and four buttons, tracks hand orientation
// and sends it to the robot 50 times a second.
// Onboard LED: off = searching for the robot's Wi-Fi, blinking = joined but no
// reply from the robot, solid = linked.

#include <stdio.h>

#include "pico/stdlib.h"

#include "buttons.h"
#include "config.h"
#include "gesture.h"
#include "imu.h"
#include "wireless.h"

int main(void)
{
    stdio_init_all();
    buttons_init();
    wireless_init();

    motion_t motion;
    gesture_reset(&motion);
    bool imu_ok = false;
    uint32_t imu_retry = 0, last_buttons = 0, last_send = 0, last_print = 0;

    for (;;) {
        const uint32_t now = time_us_32();

        if (!imu_ok && now - imu_retry >= 1000000) {
            imu_ok = imu_init();
            if (imu_ok) gesture_reset(&motion);  // Recalibrates: hold still for 1 s.
            imu_retry = now;
        }
        imu_sample_t sample;
        if (imu_ok && imu_data_ready()) {
            imu_ok = imu_read(&sample);
            if (imu_ok) gesture_update(&motion, &sample);
        }

        if (now - last_buttons >= BUTTON_POLL_US) {
            buttons_poll();
            last_buttons = now;
        }

        wireless_poll();
        if (now - last_send >= SEND_PERIOD_US) {
            glove_state_t state = {
                .type = LINK_GLOVE_STATE,
                .buttons_held = buttons_held(),
                .imu_ok = imu_ok && motion.calibrated,
                .roll_deg = motion.roll_deg,
                .pitch_deg = motion.pitch_deg,
                .yaw_deg = motion.yaw_deg,
            };
            for (int i = 0; i < BUTTON_COUNT; ++i) state.presses[i] = buttons_presses(i);
            for (int i = 0; i < 3; ++i) state.gyro_dps[i] = motion.gyro_dps[i];
            wireless_send(&state);
            last_send = now;
        }

        robot_status_t robot = {0};
        const bool linked = wireless_reply_age(&robot) < LINK_TIMEOUT_US;
        wireless_set_led(linked || (wireless_joined() && now / 250000 % 2));

        if (now - last_print >= 200000) {
            printf("imu=%s roll=%6.1f pitch=%6.1f yaw=%6.1f buttons=0x%x link=%s wifi=%s\n",
                   !imu_ok ? "missing" : motion.calibrated ? "ok" : "calibrating",
                   motion.roll_deg, motion.pitch_deg, motion.yaw_deg, buttons_held(),
                   linked ? (robot.armed ? "armed" : "ok") : wireless_joined() ? "no-reply" : "searching",
                   wireless_status_name());
            last_print = now;
        }
    }
}

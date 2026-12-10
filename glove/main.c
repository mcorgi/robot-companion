// Glove firmware: reads the MPU6050 and eight buttons, tracks hand orientation
// and sends it to the robot 50 times a second.
// It is also the robot's wireless console while its USB port is open on the
// laptop: lines typed here go to the robot, and the robot's output appears
// here. "!imu" toggles the glove's own status lines (off by default), and
// "!wifi" restarts the Wi-Fi on both boards. It also
// answers the "!id" and "!ota ..." lines, so "Flash Robot over Wi-Fi"
// works through it (see docs/protocol.md).
// Onboard LED: off = searching for the robot's Wi-Fi, blinking = joined but no
// reply from the robot, solid = linked.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#include "buttons.h"
#include "config.h"
#include "gesture.h"
#include "imu.h"
#include "wireless.h"

#define CONSOLE_KEEPALIVE_US 500000u  // Tells the robot where to send its output.
#define CONSOLE_LINE_IDLE_US 30000u   // "No line ending" monitors: send after 30 ms idle.

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Lines starting with '!' stay on the glove: "!id" and "!ota ...", which
// .vscode/flash-ota.ps1 uses, plus "!imu".
static void glove_command(const char *line, bool *show_imu)
{
    static uint8_t packet[5 + OTA_CHUNK];
    unsigned length = 0;
    if (strcmp(line, "!wifi") == 0) {
        // Both boards: ask the robot to restart its access point, then restart ours.
        wireless_console_send("wifi\n", 5);
        sleep_ms(100);
        puts(wireless_restart() ? "[glove] Wi-Fi restarted on both boards; rejoining (a few seconds)"
                                : "[glove] Wi-Fi restart failed");
        return;
    } else if (strcmp(line, "!imu") == 0) {
        *show_imu = !*show_imu;
        puts(*show_imu ? "[glove] imu lines on (!imu turns them off)" : "[glove] imu lines off");
        return;
    } else if (strcmp(line, "!id") == 0) {
        *show_imu = false;  // Keep the update script's replies clean.
        puts("!bridge");
        return;
    } else if (strncmp(line, "!ota begin ", 11) == 0) {
        char *end;
        const uint32_t size = strtoul(line + 11, &end, 10);
        const uint32_t crc = strtoul(end, NULL, 16);
        packet[0] = LINK_OTA_BEGIN;
        memcpy(packet + 1, &size, 4);
        memcpy(packet + 5, &crc, 4);
        length = 9;
    } else if (strncmp(line, "!ota data ", 10) == 0) {
        char *hex;
        const uint32_t offset = strtoul(line + 10, &hex, 10);
        while (*hex == ' ') ++hex;
        packet[0] = LINK_OTA_DATA;
        memcpy(packet + 1, &offset, 4);
        length = 5;
        for (; hex[0] && hex[1] && length < sizeof packet; hex += 2) {
            const int hi = hex_digit(hex[0]), lo = hex_digit(hex[1]);
            if (hi < 0 || lo < 0) break;
            packet[length++] = (uint8_t)(hi << 4 | lo);
        }
    } else if (strcmp(line, "!ota end") == 0) {
        packet[0] = LINK_OTA_END;
        length = 1;
    } else {
        printf("!error unknown glove command: %s\n", line);
        return;
    }
    uint8_t status;
    uint32_t value;
    if (wireless_ota_exchange(packet, length, &status, &value)) {
        printf("!ota %u %lu\n", status, (unsigned long)value);
    } else {
        puts("!ota timeout");
    }
}

// Relays the laptop's serial port to the robot's console. Only while a serial
// monitor has the port open, so a glove that is merely USB-powered doesn't
// pull the robot's console output over to itself.
static void relay_console(uint32_t now, bool *show_imu)
{
    static char line[32 + 2 * OTA_CHUNK];  // Long enough for an !ota data line.
    static unsigned length;
    static uint32_t last_char, last_send;
    static bool was_linked;

    int c;
    while ((c = wireless_console_getc()) >= 0) putchar(c);
    if (!stdio_usb_connected()) return;

    while ((c = getchar_timeout_us(0)) >= 0) {
        last_char = now;
        if (c == '\r' || c == '\n') {
            line[length] = 0;
            if (line[0] == '!') {
                glove_command(line, show_imu);
            } else if (length) {
                line[length++] = '\n';
                wireless_console_send(line, length);
                last_send = now;
            }
            length = 0;
        } else if (length < sizeof line - 2) {
            line[length++] = (char)c;
        }
    }
    if (length && line[0] != '!' && now - last_char > CONSOLE_LINE_IDLE_US) {
        line[length++] = '\n';
        wireless_console_send(line, length);
        last_send = now;
        length = 0;
    }
    if (now - last_send > CONSOLE_KEEPALIVE_US) {
        wireless_console_send("", 0);
        last_send = now;
    }
    const bool linked = wireless_console_age() < 2000000u;
    if (linked != was_linked) {
        puts(linked ? "[glove] console linked to robot: type commands here (!imu shows glove data)"
                    : "[glove] robot console not replying");
        was_linked = linked;
    }
}

int main(void)
{
    stdio_init_all();
    buttons_init();
    wireless_init();

    motion_t motion;
    gesture_reset(&motion);
    bool imu_ok = false;
    uint32_t imu_retry = 0, last_buttons = 0, last_send = 0, last_print = 0, last_wifi_check = 0;
    bool show_imu = false;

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
        if (now - last_wifi_check >= 2000000) {
            wireless_check();
            last_wifi_check = now;
        }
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

        relay_console(now, &show_imu);

        if (show_imu && now - last_print >= 200000) {
            printf("imu=%s roll=%6.1f pitch=%6.1f yaw=%6.1f buttons=0x%x link=%s wifi=%s\n",
                   !imu_ok ? "missing" : motion.calibrated ? "ok" : "calibrating",
                   motion.roll_deg, motion.pitch_deg, motion.yaw_deg, buttons_held(),
                   linked ? (robot.armed ? "armed" : "ok") : wireless_joined() ? "no-reply" : "searching",
                   wireless_status_name());
            last_print = now;
        }
    }
}

#ifndef COMMON_PROTOCOL_H
#define COMMON_PROTOCOL_H

// Wireless link between the glove and the robot (both Pico W). The robot hosts
// a Wi-Fi access point, the glove joins it and sends a glove_state_t every
// 20 ms, and the robot answers each one with a robot_status_t.
// Packets are these structs sent as raw bytes: both boards use the same chip
// and compiler, so the layout matches on both ends.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// Flash BOTH boards after changing these. The password needs 8+ characters.
#define LINK_SSID "robot-companion"
#define LINK_PASSWORD "balance-bot-42"
#define LINK_ROBOT_IP "192.168.4.1"   // Pico W access point default.
#define LINK_UDP_PORT 4210

// Packet type tags. Change them whenever a struct changes, so a board running
// old firmware ignores the new packets instead of misreading them.
#define LINK_GLOVE_STATE 0xA1
#define LINK_ROBOT_STATUS 0xB1

typedef struct __attribute__((packed)) {
    uint8_t type;                         // LINK_GLOVE_STATE
    uint8_t buttons_held;                 // Bit n is set while button n+1 is held.
    uint8_t presses[4];                   // Presses per button since boot, wrapping.
    bool imu_ok;
    float roll_deg, pitch_deg, yaw_deg;   // Hand orientation.
    float gyro_dps[3];                    // Hand rotation rate, degrees/second.
} glove_state_t;

typedef struct __attribute__((packed)) {
    uint8_t type;                         // LINK_ROBOT_STATUS
    uint8_t state;                        // robot_state_t, see robot/safety.h
    bool armed;                           // A glove press has armed the robot.
    float pitch_deg;
} robot_status_t;

// Copies a received packet into *out if its length and type tag match.
static inline bool link_decode(const void *data, size_t length, uint8_t type, void *out,
                               size_t size)
{
    if (length != size || *(const uint8_t *)data != type) return false;
    memcpy(out, data, size);
    return true;
}

#endif

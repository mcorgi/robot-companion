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

// Wireless serial console between the robot and the bridge (a Pico W on the
// laptop's USB). Each packet is the tag byte followed by raw console text, at
// most LINK_CONSOLE_MAX bytes. The bridge sends complete lines, plus an empty
// packet every 500 ms so the robot knows where to send its output.
#define LINK_CONSOLE_IN 0xC1    // Bridge to robot: typed commands.
#define LINK_CONSOLE_OUT 0xC2   // Robot to bridge: everything the robot prints.
#define LINK_CONSOLE_MAX 512
#define LINK_BRIDGE_IP "192.168.4.3"

// Over-the-air update, bridge to robot. Each packet gets one LINK_OTA_REPLY:
//   BEGIN: tag, uint32 image size, uint32 CRC-32 of the image
//   DATA:  tag, uint32 offset, then up to OTA_CHUNK bytes (offsets in order,
//          each a multiple of OTA_CHUNK)
//   END:   tag; the robot checks the CRC, replies, then installs and reboots
//   REPLY: tag, uint8 status, uint32 value (bytes written so far, or the CRC)
#define LINK_OTA_BEGIN 0xD1
#define LINK_OTA_DATA 0xD2
#define LINK_OTA_END 0xD3
#define LINK_OTA_REPLY 0xD4
#define OTA_CHUNK 1024
enum { OTA_OK, OTA_ARMED, OTA_TOO_BIG, OTA_NOT_STARTED, OTA_BAD_OFFSET, OTA_CRC_FAIL,
       OTA_FLASH_ERROR };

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

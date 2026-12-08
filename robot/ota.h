#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Over-the-air update, received through the bridge (see docs/protocol.md).
// The new image is written to the upper 1 MB of flash. Once its CRC checks
// out, core 0 copies it over the running program from RAM and reboots.
// If anything goes wrong, BOOTSEL over USB still works.

// Core 1: handles one LINK_OTA_* packet and fills a LINK_OTA_REPLY.
// Refuses to start while the robot is armed. Returns the reply length.
size_t ota_handle(const uint8_t *packet, size_t length, uint8_t *reply);
// True from a begin packet until reboot: core 0 keeps the motors off.
bool ota_in_progress(void);
// True once a complete, verified image is waiting.
bool ota_ready(void);
// Core 0 only: copies the staged image over the program and reboots.
void ota_apply(void) __attribute__((noreturn));
// Core 0 calls this every tick so core 1 can refuse updates while armed.
void ota_set_armed(bool armed);

// Core 0, once at boot: true if this boot follows an OTA install. Clears the mark.
bool ota_just_installed(void);

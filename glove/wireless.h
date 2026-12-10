#ifndef GLOVE_WIRELESS_H
#define GLOVE_WIRELESS_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

// Joins the robot's Wi-Fi and exchanges UDP packets with it. Replies are
// received by the Wi-Fi driver's interrupt.

bool wireless_init(void);
// Stops and restarts the radio; it then rejoins the robot by itself.
bool wireless_restart(void);
// Call every 2 s: restarts the radio if the Wi-Fi chip stops responding.
void wireless_check(void);
// Call from the main loop: (re)starts joining the robot's Wi-Fi when needed.
void wireless_poll(void);
bool wireless_joined(void);
const char *wireless_status_name(void);
void wireless_send(const glove_state_t *state);
// Microseconds since the robot last replied (UINT32_MAX if never).
uint32_t wireless_reply_age(robot_status_t *status);
void wireless_set_led(bool on);

// Robot console relay (the glove as bridge): send one typed line, read the
// robot's printed text a character at a time (-1 when none), and how long
// since the robot last sent console text (UINT32_MAX if never).
void wireless_console_send(const char *text, unsigned length);
int wireless_console_getc(void);
uint32_t wireless_console_age(void);
// Sends one OTA packet and waits up to 2 s for the robot's reply.
bool wireless_ota_exchange(const void *packet, unsigned length, uint8_t *status, uint32_t *value);

#endif

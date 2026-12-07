#ifndef GLOVE_WIRELESS_H
#define GLOVE_WIRELESS_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

// Joins the robot's Wi-Fi and exchanges UDP packets with it. Replies are
// received by the Wi-Fi driver's interrupt.

bool wireless_init(void);
// Call from the main loop: (re)starts joining the robot's Wi-Fi when needed.
void wireless_poll(void);
bool wireless_joined(void);
const char *wireless_status_name(void);
void wireless_send(const glove_state_t *state);
// Microseconds since the robot last replied (UINT32_MAX if never).
uint32_t wireless_reply_age(robot_status_t *status);
void wireless_set_led(bool on);

#endif

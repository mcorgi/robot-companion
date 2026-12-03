#ifndef ROBOT_WIRELESS_H
#define ROBOT_WIRELESS_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

// Hosts the robot's Wi-Fi access point and answers glove packets. Call
// wireless_init from core 1 so the Wi-Fi interrupts stay off the balance core.

bool wireless_init(void);
// Microseconds since the last glove packet (UINT32_MAX if never).
uint32_t wireless_glove_age(glove_state_t *state);
// Sets what the robot sends back in each reply.
void wireless_set_status(const robot_status_t *status);

#endif

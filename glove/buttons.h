#ifndef GLOVE_BUTTONS_H
#define GLOVE_BUTTONS_H

#include <stdint.h>

#include "protocol.h"

#define BUTTON_COUNT GLOVE_BUTTONS

// Active-low buttons with internal pull-ups. Polled rather than interrupt-driven
// because contact bounce would fire a burst of interrupts on every press.
void buttons_init(void);
void buttons_poll(void);        // Call every BUTTON_POLL_US.
uint8_t buttons_held(void);     // Bit n set while button n+1 is held.
uint8_t buttons_presses(int n); // Presses of button n+1 since boot, wrapping.

#endif

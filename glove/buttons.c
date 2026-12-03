#include "buttons.h"

#include "pico/stdlib.h"

#include "config.h"

#define STABLE_SAMPLES 4   // A change must hold for 4 polls (20 ms) to count.

static const uint pins[BUTTON_COUNT] = BUTTON_PINS;
static uint8_t count[BUTTON_COUNT];
static uint8_t held;
static uint8_t presses[BUTTON_COUNT];

void buttons_init(void)
{
    for (int i = 0; i < BUTTON_COUNT; ++i) {
        gpio_init(pins[i]);
        gpio_pull_up(pins[i]);
    }
}

void buttons_poll(void)
{
    for (int i = 0; i < BUTTON_COUNT; ++i) {
        const bool down = !gpio_get(pins[i]);
        const uint8_t bit = 1u << i;
        if (down != (bool)(held & bit)) {
            if (++count[i] < STABLE_SAMPLES) continue;
            held ^= bit;
            if (down) ++presses[i];
        }
        count[i] = 0;
    }
}

uint8_t buttons_held(void)
{
    return held;
}

uint8_t buttons_presses(int n)
{
    return presses[n];
}

#include <stdio.h>

#include "pico/stdlib.h"

#ifndef PICO_DEFAULT_LED_PIN
#include "pico/cyw43_arch.h"
#endif

#include "display.h"

static int init_led(void)
{
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    return 0;
#else
    return cyw43_arch_init();
#endif
}

static void set_led(bool on)
{
#ifdef PICO_DEFAULT_LED_PIN
    gpio_put(PICO_DEFAULT_LED_PIN, on);
#else
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
#endif
}

int main(void)
{
    stdio_init_all();
    puts("OLED check: starting");
    const int led_status = init_led();
    const bool led_ready = led_status == 0;
    if (led_ready) {
        set_led(true);
    }

    display_init();
    for (int y = 0; y < DISPLAY_HEIGHT; ++y) {
        for (int x = 0; x < DISPLAY_WIDTH; ++x) {
            display_set_pixel(x, y, ((x / 16 + y / 16) % 2) == 0);
        }
    }
    display_show();

    for (;;) {
        if (led_ready) {
            set_led(true);
        }
        display_diagnostic_all_on(true);
        sleep_ms(500);
        display_diagnostic_all_on(false);
        if (led_ready) {
            set_led(false);
        }
        sleep_ms(1500);
        printf("OLED check running. LED init: %d\n", led_status);
    }
}

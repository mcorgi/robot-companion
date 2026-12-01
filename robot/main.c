#include "pico/stdlib.h"

#include "display.h"
#include "eyes.h"

int main(void)
{
    // USB serial: gives a COM port for printf and lets picotool reboot
    // the board into BOOTSEL itself (no button press needed to flash).
    stdio_init_all();

    display_init();
    eyes_demo_start();

    for (;;) {
        eyes_demo_cycle();
    }
}

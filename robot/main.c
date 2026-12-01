#include "display.h"
#include "eyes.h"

int main(void)
{
    display_init();
    eyes_demo_start();

    for (;;) {
        eyes_demo_cycle();
    }
}

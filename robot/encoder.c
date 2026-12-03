#include "encoder.h"

#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "config.h"

static uint8_t previous[2];
static volatile uint32_t counts[2];

static uint8_t ab(uint a)
{
    return (gpio_get_all() >> a) & 3u;
}

static void on_edge(uint gpio, uint32_t events)
{
    (void)events;
    static const int8_t delta[16] = {0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};
    unsigned wheel = gpio >= RIGHT_ENCODER_A;
    uint8_t next = ab(wheel ? RIGHT_ENCODER_A : LEFT_ENCODER_A);
    counts[wheel] += delta[previous[wheel] * 4 + next] *
                     (wheel ? RIGHT_ENCODER_SIGN : LEFT_ENCODER_SIGN);
    previous[wheel] = next;
}

void encoder_init(void)
{
    for (unsigned wheel = 0; wheel < 2; ++wheel) {
        uint a = wheel ? RIGHT_ENCODER_A : LEFT_ENCODER_A;
        for (uint pin = a; pin <= a + 1; ++pin) {
            gpio_init(pin);
            gpio_pull_up(pin);
        }
        previous[wheel] = ab(a);
        uint32_t edges = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;
        gpio_set_irq_enabled_with_callback(a, edges, true, on_edge);
        gpio_set_irq_enabled(a + 1, edges, true);
    }
}

wheel_counts_t encoder_counts(void)
{
    uint32_t saved = save_and_disable_interrupts();
    wheel_counts_t snapshot = {(int32_t)counts[0], (int32_t)counts[1]};
    restore_interrupts(saved);
    return snapshot;
}

#include "encoder.h"

#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "config.h"
#include "quadrature_encoder.pio.h"

// Each wheel's A/B pair is decoded by its own PIO state machine, so no edge is
// ever missed and the CPU takes no interrupts. Call encoder_init before the
// Wi-Fi driver starts: this program must sit at PIO instruction 0.

static PIO pio = pio0;
static uint sm[2];

static void start_wheel(unsigned wheel, uint pin_a)
{
    sm[wheel] = (uint)pio_claim_unused_sm(pio, true);
    for (uint pin = pin_a; pin <= pin_a + 1; ++pin) {
        pio_gpio_init(pio, pin);
        gpio_pull_up(pin);
    }
    pio_sm_set_consecutive_pindirs(pio, sm[wheel], pin_a, 2, false);

    pio_sm_config c = quadrature_encoder_program_get_default_config(0);
    sm_config_set_in_pins(&c, pin_a);
    sm_config_set_in_shift(&c, false, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, 1.0f);  // Full speed: samples every ~10 cycles.
    pio_sm_init(pio, sm[wheel], 0, &c);
    pio_sm_set_enabled(pio, sm[wheel], true);
}

void encoder_init(void)
{
    pio_add_program_at_offset(pio, &quadrature_encoder_program, 0);
    start_wheel(0, LEFT_ENCODER_A);
    start_wheel(1, RIGHT_ENCODER_A);
}

// The state machine pushes constantly. Drain the FIFO plus one more entry so
// the value returned is never stale.
static int32_t read_count(uint state_machine)
{
    uint32_t value = 0;
    for (uint n = pio_sm_get_rx_fifo_level(pio, state_machine) + 1; n > 0; --n) {
        value = pio_sm_get_blocking(pio, state_machine);
    }
    return (int32_t)value;
}

wheel_counts_t encoder_counts(void)
{
    return (wheel_counts_t){LEFT_ENCODER_SIGN * read_count(sm[0]),
                            RIGHT_ENCODER_SIGN * read_count(sm[1])};
}

#include "motor.h"

#include <math.h>
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include "config.h"

enum { PWM_COUNTS = 1000, PWM_HZ = 20000 };

static void init_pair(uint ia)
{
    uint slice = pwm_gpio_to_slice_num(ia);
    pwm_config config = pwm_get_default_config();
    pwm_config_set_wrap(&config, PWM_COUNTS - 1);
    pwm_config_set_clkdiv(&config, (float)clock_get_hz(clk_sys) / (PWM_HZ * PWM_COUNTS));
    pwm_init(slice, &config, false);
    pwm_set_both_levels(slice, 0, 0);
    gpio_set_function(ia, GPIO_FUNC_PWM);
    gpio_set_function(ia + 1, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

void motor_init(void)
{
    init_pair(LEFT_MOTOR_IA);
    init_pair(RIGHT_MOTOR_IA);
}

// L298N with ENA/ENB held high: PWM one input while the other stays low.
// During the off part of each period both inputs are low, which the L298
// treats as a brake. Drive/brake PWM gives a speed response closer to linear in
// duty than drive/coast, which helps the balance loop.
static void set_pair(uint ia, float duty)
{
    uint16_t level = (uint16_t)(fminf(fabsf(duty), MAX_DUTY) * PWM_COUNTS);
    pwm_set_both_levels(pwm_gpio_to_slice_num(ia),
                        duty > 0 ? level : 0, duty < 0 ? level : 0);
}

void motor_drive(float left, float right)
{
    set_pair(LEFT_MOTOR_IA, LEFT_MOTOR_SIGN * left);
    set_pair(RIGHT_MOTOR_IA, RIGHT_MOTOR_SIGN * right);
}

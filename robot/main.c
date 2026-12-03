#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hardware/watchdog.h"
#include "pico/critical_section.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "balance.h"
#include "behavior.h"
#include "config.h"
#include "display.h"
#include "distance.h"
#include "encoder.h"
#include "eyes.h"
#include "estimator.h"
#include "motor.h"
#include "safety.h"
#include "wireless.h"

// Core 0 runs only the 5 ms balance loop. Core 1 owns everything slower or
// interrupt-heavy: USB serial, the range sensor, the OLED and the Wi-Fi link.

typedef struct {
    int mm;
    unsigned near_samples;
    uint32_t range_us, command_us;
    int command;
    bool glove_fresh;        // A glove packet arrived within GLOVE_TIMEOUT_US.
    glove_state_t glove;     // Latest glove data, for future glove commands.
    uint32_t arm_events;     // Counts glove arm-button presses seen while linked.
} inputs_t;

typedef struct {
    robot_state_t state;
    motion_t motion;
    bool imu_fresh, arm_requested;
    float pitch, roll, rate, target, duty;
    wheel_counts_t wheels;
} telemetry_t;

// All peripheral I/O on core 1 happens outside this short snapshot lock.
static critical_section_t lock;
static inputs_t inputs;
static telemetry_t telemetry;

// Turns glove arm-button presses into events. Presses made while the link was
// down are ignored, so an old press can never arm the robot later.
static void track_arm_presses(inputs_t *in, bool fresh)
{
    static bool have_baseline;
    static uint8_t baseline;
    const uint8_t presses = in->glove.presses[GLOVE_ARM_BUTTON];
    if (!fresh) {
        have_baseline = false;
    } else if (!have_baseline) {
        baseline = presses;
        have_baseline = true;
    } else if (presses != baseline) {
        in->arm_events += (uint8_t)(presses - baseline);
        baseline = presses;
    }
}

static void peripherals(void)
{
    // Starting these here puts their interrupts on core 1. USB stdio starts on core 0 in main().
    display_init();
    const bool radio = wireless_init();

    inputs_t in = {0};
    bool ranging = false;
    absolute_time_t retry = get_absolute_time();
    uint32_t last_result = 0, last_print = 0, last_frame = 0;
    for (;;) {
        if (!ranging && time_reached(retry)) {
            ranging = distance_init() == DISTANCE_OK && distance_start_continuous(0);
            retry = make_timeout_time_ms(2000);
            last_result = time_us_32();
        }
        uint32_t now = time_us_32();
        if (ranging) {
            distance_reading_t reading;
            if (now - last_result > 500000) {
                ranging = false;
                in.mm = 0;
                in.near_samples = 0;
                retry = make_timeout_time_ms(1000);
            } else if (distance_poll(&reading)) {
                int mm = distance_reading_valid(&reading) && reading.mm <= 2000 ? reading.mm : 0;
                last_result = now;
                in.range_us = now;
                in.mm = mm;
                if (mm > 0 && mm < 200) {
                    if (in.near_samples < 2) ++in.near_samples;
                } else in.near_samples = 0;
            }
        }
        int key = getchar_timeout_us(0);
        if (key > 0 && key < 128 && strchr("wsadxbpg", key)) {
            in.command = key;
            in.command_us = now;
        }
        if (now - in.command_us >= 1200000) in.command = 0;

        in.glove_fresh = radio && wireless_glove_age(&in.glove) < GLOVE_TIMEOUT_US;
        track_arm_presses(&in, in.glove_fresh);

        critical_section_enter_blocking(&lock);
        inputs = in;
        telemetry_t t = telemetry;
        critical_section_exit(&lock);

        const int range_mm = now - in.range_us < 150000 ? in.mm : 0;
        if (radio) {
            const robot_status_t status = {.state = t.state, .armed = t.arm_requested,
                                           .pitch_deg = t.pitch};
            wireless_set_status(&status);
        }

        if (now - last_frame >= 100000) {
            int height = t.state == BALANCING ? 40 : 8;
            if (t.state == WAIT_UPRIGHT && t.arm_requested) height = 20;  // Armed, waiting.
            if (t.state == BALANCING && now / 100000 % 36 == 0) height = 4;
            if (t.state > BALANCING) height = 2;
            eyes_status(height, t.motion == TURN ? 8 : 0);
            last_frame = now;
        }
        if (now - last_print >= 250000) {
            static const char *const states[] = {"WAIT_UPRIGHT","BALANCING","FALLEN","IMU_LOST","LOOP_FAULT"};
            static const char *const motions[] = {"hold","back","turn"};
            printf("%s%s imu=%s pitch=%.2f roll=%.2f rate=%.1f target=%.2f duty=%.3f "
                   "left=%ld right=%ld range_mm=%d avoid=%s",
                   states[t.state], t.state == WAIT_UPRIGHT && t.arm_requested ? "(armed)" : "",
                   t.imu_fresh ? "ok" : "stale", t.pitch, t.roll,
                   t.rate, t.target, t.duty, (long)t.wheels.left, (long)t.wheels.right,
                   range_mm, motions[t.motion]);
            printf(" glove=%s\n", !radio ? "wifi-failed" : in.glove_fresh ? "ok" : "none");
            last_print = now;
        }
        sleep_ms(5);
    }
}

static int32_t count_delta(int32_t now, int32_t previous)
{
    return (int32_t)((uint32_t)now - (uint32_t)previous);
}

int main(void)
{
    // USB stdio on core 0, before core 1 starts: its interrupt handlers and
    // background task then run on core 0. Core 1 still prints and reads keys.
    stdio_init_all();
    motor_init();
    // Before core 1 starts Wi-Fi: the encoder program must claim PIO address 0.
    encoder_init();
    critical_section_init(&lock);
    multicore_launch_core1(peripherals);
    bool imu_ready = false;
    absolute_time_t imu_retry = get_absolute_time();

    attitude_t attitude = {0};
    balance_t controller = {0};
    behavior_t behavior = {0};
    safety_t safety = {0};
    uint32_t arm_events_seen = 0;
    if (watchdog_enable_caused_reboot()) safety.state = LOOP_FAULT;
    watchdog_enable(100, true);
    wheel_counts_t previous = encoder_counts();
    uint32_t last = time_us_32();
    absolute_time_t next = get_absolute_time();
    for (;;) {
        if (!imu_ready && safety.state == WAIT_UPRIGHT && time_reached(imu_retry)) {
            // Reset/product-ID negotiation can take seconds. Motors are off in WAIT_UPRIGHT.
            watchdog_disable();
            imu_ready = estimator_start();
            watchdog_enable(100, true);
            imu_retry = make_timeout_time_ms(2000);
            last = time_us_32();
            next = get_absolute_time();
        }
        next = delayed_by_us(next, CONTROL_PERIOD_US);
        sleep_until(next);
        uint32_t now = time_us_32();
        uint32_t elapsed = now - last;
        last = now;
        bool late = elapsed > 3 * CONTROL_PERIOD_US;
        if (late) next = get_absolute_time();

        if (imu_ready) imu_ready = estimator_poll(&attitude);
        bool fresh = attitude.valid && time_us_32() - attitude.received_us < 35000;
        wheel_counts_t wheels = encoder_counts();
        int32_t dl = count_delta(wheels.left, previous.left);
        int32_t dr = count_delta(wheels.right, previous.right);
        previous = wheels;
        critical_section_enter_blocking(&lock);
        inputs_t in = inputs;
        critical_section_exit(&lock);
        const bool arm_press = in.arm_events != arm_events_seen;
        arm_events_seen = in.arm_events;
        safety_step(&safety, now, fresh, &attitude, dl == 0 && dr == 0, late, arm_press);
        if (safety.state == BALANCING) {
            uint32_t sample_time = time_us_32();
            int mm = sample_time - in.range_us < 150000 ? in.mm : 0;
            uint32_t cmd_age = sample_time - in.command_us;
            int cmd = in.command;
            // Glove gestures will become movement commands here. Until then the
            // glove only arms the robot, and losing the glove link leaves it
            // balancing in place.
            if (cmd == 'x' && cmd_age < 400000) {
                behavior.motion = HOLD;
                behavior.responded = true;
            } else {
                behavior_step(&behavior, now, attitude.yaw, mm, in.near_samples >= 2);
            }
            float speed = 0, turn = 0, bow = 0;
            if (behavior.motion == BACK_UP) speed = -0.5f * MAX_SPEED_CPS;
            else if (behavior.motion == TURN) turn = TURN_DUTY;
            else if (cmd == 'p' && cmd_age < 1200000) turn = TURN_DUTY;
            else if (cmd == 'g' && cmd_age < 900000)
                turn = (cmd_age / 150000) % 2 ? -TURN_DUTY : TURN_DUTY;
            else if (cmd == 'b' && cmd_age < 600000 && mm >= 320)
                bow = 2.0f * sinf(3.141593f * cmd_age / 600000);
            else if (cmd_age < 400000) {
                if (cmd == 'w' && mm >= 320) speed = 0.5f * MAX_SPEED_CPS;
                else if (cmd == 's') speed = -0.5f * MAX_SPEED_CPS;
                else if (cmd == 'a') turn = -TURN_DUTY;
                else if (cmd == 'd') turn = TURN_DUTY;
            }
            balance_step(&controller, fmaxf(elapsed, 1) * 1e-6f,
                         0.5f * ((float)dl + (float)dr), attitude.pitch,
                         attitude.pitch_rate, speed == 0, speed, turn, bow);
            motor_drive(controller.left, controller.right);
        } else {
            motor_drive(0, 0);
            controller = (balance_t){0};
        }
        critical_section_enter_blocking(&lock);
        telemetry = (telemetry_t){safety.state, behavior.motion, fresh, safety.arm_requested,
            attitude.pitch, attitude.roll, attitude.pitch_rate, controller.target_pitch,
            controller.duty, wheels};
        critical_section_exit(&lock);
        watchdog_update();
    }
}

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hardware/watchdog.h"
#include "pico/critical_section.h"
#include "pico/flash.h"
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
#include "ota.h"
#include "safety.h"
#include "tuning.h"
#include "wireless.h"

// Core 0 runs the 5 ms balance loop and services USB interrupts. Core 1 prints
// telemetry, reads commands and manages the range sensor, OLED and Wi-Fi link.

typedef struct {
    int mm;
    unsigned near_samples;
    uint32_t range_us, command_us;
    int command;
    bool glove_fresh;        // A glove packet arrived within GLOVE_TIMEOUT_US.
    glove_state_t glove;     // Latest glove data, for future glove commands.
    uint32_t arm_events;     // Glove arm presses seen while linked, plus USB "arm".
    uint32_t disarm_events;  // USB "stop" or a lone space.
} inputs_t;

typedef struct {
    robot_state_t state;
    motion_t motion;
    bool imu_fresh, arm_requested;
    float pitch, roll, yaw, pitch_rate;
    float target_pitch, velocity, duty;
    wheel_counts_t wheels;
} telemetry_t;

static const char *const state_names[] = {"WAIT_UPRIGHT", "BALANCING", "FALLEN",
                                          "IMU_LOST", "LOOP_FAULT"};

// All peripheral I/O on core 1 happens outside this short snapshot lock.
static critical_section_t lock;
static bool ota_installed;  // This boot follows an OTA install.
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

// Movement commands, as a word or the single key.
static const struct {
    const char *word;
    char key;
} commands[] = {
    {"forward", 'w'}, {"back", 's'}, {"backward", 's'}, {"left", 'a'}, {"right", 'd'},
    {"halt", 'x'}, {"circle", 'c'}, {"spin", 'p'}, {"wiggle", 'g'}, {"bow", 'b'},
};

static char command_key(const char *line)
{
    if (line[0] && !line[1] && strchr("wsadxbpgc", line[0])) return line[0];
    for (unsigned i = 0; i < sizeof commands / sizeof commands[0]; ++i) {
        if (strcmp(line, commands[i].word) == 0) return commands[i].key;
    }
    return 0;
}

static const char *command_name(int key)
{
    for (unsigned i = 0; i < sizeof commands / sizeof commands[0]; ++i) {
        if (commands[i].key == key) return commands[i].word;
    }
    return "none";
}

static void print_help(void)
{
    puts("arm | stop (or a lone space) | still | log | gains | version | help | <gain> <value>\n"
         "move 5 s: forward (w) back (s) left (a) right (d); halt (x) ends it\n"
         "also: circle (c) spin (p) wiggle (g) bow (b)\n"
         "gains: akp aki akd skp ski pkp spkp trim lean dead max hkp cspd ctrn\n"
         "       mspd macc trate kacc kq kr");
}

// One serial line. The serial monitor sends a whole line at once, so a line
// also ends after 30 ms with no new characters (for "no line ending").
static void handle_line(const char *line, inputs_t *in, uint32_t now, bool *fast_log)
{
    if (strcmp(line, " ") == 0 || strcmp(line, "stop") == 0) {
        ++in->disarm_events;
        puts("disarmed");
    } else if (strcmp(line, "arm") == 0) {
        ++in->arm_events;
        puts("arm requested: hold it upright and still for 2 s");
    } else if (strcmp(line, "log") == 0) {
        *fast_log = !*fast_log;
        if (*fast_log) puts("ms,state,pitch,rate,target,velocity,duty");
    } else if (strcmp(line, "version") == 0) {
        puts("robot firmware built " __DATE__ " " __TIME__);
    } else if (strcmp(line, "help") == 0) {
        print_help();
    } else if (command_key(line)) {
        in->command = command_key(line);
        in->command_us = now;
        printf("command: %s\n", command_name(in->command));
    } else if (!tuning_command(line)) {
        printf("unknown: '%s' (send help)\n", line);
    }
}

static void read_serial(inputs_t *in, uint32_t now, bool *fast_log)
{
    static char line[32];
    static unsigned length;
    static uint32_t last_char_us;
    int c;
    while ((c = getchar_timeout_us(0)) >= 0) {
        if (c == '\r' || c == '\n') {
            if (length) {
                line[length] = 0;
                handle_line(line, in, now, fast_log);
            }
            length = 0;
        } else if (length < sizeof line - 1) {
            line[length++] = (char)c;
        }
        last_char_us = now;
    }
    if (length && now - last_char_us > 30000) {
        line[length] = 0;
        handle_line(line, in, now, fast_log);
        length = 0;
    }
}

static void peripherals(void)
{
    display_init();
    const bool radio = wireless_init();

    inputs_t in = {0};
    bool ranging = false, fast_log = false;
    bool ota_note = ota_installed;
    const uint32_t boot_us = time_us_32();
    absolute_time_t retry = get_absolute_time();
    uint32_t last_result = 0, last_print = 0, last_frame = 0, last_pulse = 0;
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
        read_serial(&in, now, &fast_log);
        if (now - in.command_us >= MOVE_MS * 1000u + 100000u) in.command = 0;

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
        if (fast_log && now - last_print >= 20000) {
            printf("%lu,%d,%.2f,%.1f,%.2f,%.0f,%.3f\n", (unsigned long)(now / 1000),
                   (int)t.state, t.pitch, t.pitch_rate, t.target_pitch, t.velocity, t.duty);
            last_print = now;
        } else if (!fast_log && now - last_print >= 250000) {
            printf("%s%s pitch_deg=%.2f roll_deg=%.2f yaw_deg=%.2f pitch_rate_dps=%.1f "
                   "speed_cps=%.0f range_mm=%.0f duty=%.2f\n",
                   state_names[t.state], t.arm_requested ? " (armed)" : "",
                   t.imu_fresh ? t.pitch : NAN, t.imu_fresh ? t.roll : NAN,
                   t.imu_fresh ? t.yaw : NAN, t.imu_fresh ? t.pitch_rate : NAN,
                   t.velocity, range_mm > 0 ? (float)range_mm : NAN, t.duty);
            last_print = now;
        }
        // Every 2 s: what it's doing and every gain.
        if (!fast_log && now - last_pulse >= 2000000) {
            const uint32_t age = now - in.command_us;
            if (in.command == 'w' || in.command == 's' || in.command == 'a' || in.command == 'd') {
                printf("-- mode %s | command %s, %.1f s left\n", tuning.still ? "still" : "wander",
                       command_name(in.command), age < MOVE_MS * 1000u ? (MOVE_MS * 1000u - age) / 1e6f : 0.0f);
            } else {
                printf("-- mode %s | command %s\n", tuning.still ? "still" : "wander",
                       in.command ? command_name(in.command) : "none");
            }
            printf("-- ");
            tuning_print();
            last_pulse = now;
        }
        // Wait for the bridge to rejoin (up to 30 s) so the note isn't lost.
        if (ota_note && (wireless_bridge_connected() || now - boot_us > 30000000u)) {
            puts("OTA flashed (built " __DATE__ " " __TIME__ ")");
            ota_note = false;
        }
        if (radio) wireless_flush();  // Console output to the bridge.
        sleep_ms(5);
    }
}

static int32_t count_delta(int32_t now, int32_t previous)
{
    return (int32_t)((uint32_t)now - (uint32_t)previous);
}

int main(void)
{
    motor_init();
    // USB stdio must start on the core that owns the SDK's default alarm pool.
    stdio_init_all();
    // Before core 1 starts Wi-Fi: the encoder program must claim PIO address 0.
    encoder_init();
    critical_section_init(&lock);
    ota_installed = ota_just_installed();  // Before core 1 starts and reads it.
    multicore_launch_core1(peripherals);
    flash_safe_execute_core_init();  // Lets core 1 pause this core to write an OTA image.
    bool imu_ready = false;
    absolute_time_t imu_retry = get_absolute_time();

    attitude_t attitude = {0};
    balance_t controller = {0};
    behavior_t behavior = {0};
    safety_t safety = {0};
    uint32_t arm_events_seen = 0, disarm_events_seen = 0;
    uint32_t ota_ready_since = 0;
    float heading = 0;  // Target left - right wheel count spread.
    bool circle = false;
    float circle_turned = 0, last_yaw = 0;
    uint32_t circle_cmd_us = 0, circle_start = 0;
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
            if (!ota_in_progress()) watchdog_enable(100, true);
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
        // An OTA update pauses this core while it writes flash, so the watchdog
        // goes off, and the robot can't arm until the new image reboots it.
        if (ota_in_progress()) watchdog_disable();
        if (ota_ready()) {
            if (!ota_ready_since) ota_ready_since = now | 1;
            if (now - ota_ready_since > 300000) {  // Let core 1 send its reply first.
                motor_drive(0, 0);
                ota_apply();
            }
        }
        const bool arm_press = in.arm_events != arm_events_seen && !ota_in_progress();
        arm_events_seen = in.arm_events;
        const bool disarm = in.disarm_events != disarm_events_seen;
        disarm_events_seen = in.disarm_events;
        safety_step(&safety, now, fresh, &attitude, dl == 0 && dr == 0, late, arm_press,
                    disarm);
        ota_set_armed(safety.state == BALANCING || safety.arm_requested);
        if (safety.state == BALANCING) {
            uint32_t sample_time = time_us_32();
            int mm = sample_time - in.range_us < 150000 ? in.mm : 0;
            uint32_t cmd_age = sample_time - in.command_us;
            int cmd = in.command;
            // Glove gestures will become movement commands here. Until then the
            // glove only arms the robot, and losing the glove link leaves it
            // balancing in place.
            if (tuning.still) {
                behavior.motion = HOLD;  // Still mode ignores obstacles.
            } else if (cmd == 'x' && cmd_age < 400000) {
                behavior.motion = HOLD;
                behavior.responded = true;
            } else {
                behavior_step(&behavior, now, attitude.yaw, mm, in.near_samples >= 2);
            }
            float speed = 0, turn = 0, bow = 0;
            int steer = 0;  // -1 left, +1 right: turn by moving the heading target.
            const bool moving = cmd_age < MOVE_MS * 1000u;
            if (behavior.motion == BACK_UP) speed = -0.5f * MAX_SPEED_CPS;
            else if (behavior.motion == TURN) turn = TURN_DUTY;
            else if (cmd == 'p' && cmd_age < 1200000) turn = TURN_DUTY;
            else if (cmd == 'g' && cmd_age < 900000)
                turn = (cmd_age / 150000) % 2 ? -TURN_DUTY : TURN_DUTY;
            else if (cmd == 'b' && cmd_age < 600000 && mm >= 320)
                bow = 2.0f * sinf(3.141593f * cmd_age / 600000);
            else if (moving) {
                // Forward stops for an obstacle under 250 mm, except in still mode.
                const bool blocked = !tuning.still && mm > 0 && mm < 250;
                if (cmd == 'w' && !blocked) speed = tuning.move_speed;
                else if (cmd == 's') speed = -tuning.move_speed;
                else if (cmd == 'a') steer = -1;
                else if (cmd == 'd') steer = 1;
            }

            // 'c' drives one full circle, measured by IMU yaw. Any other
            // command or a 20 s timeout ends it early.
            if (cmd == 'c' && in.command_us != circle_cmd_us) {
                circle_cmd_us = in.command_us;
                circle_turned = 0;
                circle_start = now;
                circle = true;
                last_yaw = attitude.yaw;
            } else if (cmd && cmd != 'c') {
                circle = false;
            }
            if (circle) {
                circle_turned += fabsf(remainderf(attitude.yaw - last_yaw, 360.0f));
                last_yaw = attitude.yaw;
                if (circle_turned >= 360.0f || now - circle_start > 20000000u) circle = false;
                else if (behavior.motion == HOLD) {
                    speed = tuning.circle_speed;
                    turn = tuning.circle_turn;
                }
            }

            // Heading: the target spread (left - right counts) holds still, or
            // moves at turn_rate for left/right, and the wheels follow it. So
            // turns are smooth and motor mismatch can't rotate the robot.
            const float dt = fmaxf(elapsed, 1) * 1e-6f;
            const float spread = (float)(wheels.left - wheels.right);
            if (turn != 0) {
                heading = spread;  // Fixed-duty turns (spin, wiggle, circle, obstacle).
            } else {
                heading += steer * tuning.turn_rate * dt;
                // Keep the target within reach so a blocked wheel can't wind it up.
                heading = spread + fminf(fmaxf(heading - spread, -100.0f), 100.0f);
                turn = fminf(fmaxf(tuning.heading_kp * (heading - spread), -0.15f), 0.15f);
                if (steer && tuning.heading_kp == 0) turn = steer * TURN_DUTY;
            }

            // Encoders read the wheel relative to the body, so body tilt looks
            // like rolling. Adding pitch gives the wheel's turn against the ground.
            const float ground = 0.5f * ((float)wheels.left + (float)wheels.right) +
                                 attitude.pitch * (COUNTS_PER_WHEEL_TURN / 360.0f);
            const float accel = now - attitude.accel_us < 20000
                ? tuning.kf_accel_sign * attitude.accel_forward * COUNTS_PER_METER : 0.0f;
            balance_step(&controller, dt, ground, accel, attitude.pitch,
                         attitude.pitch_rate, speed, turn, bow);            motor_drive(controller.left, controller.right);
        } else {
            motor_drive(0, 0);
            controller = (balance_t){0};
            heading = (float)(wheels.left - wheels.right);
            circle = false;
        }
        critical_section_enter_blocking(&lock);
        telemetry = (telemetry_t){
            .state = safety.state, .motion = behavior.motion, .arm_requested = safety.arm_requested,
            .imu_fresh = fresh, .pitch = attitude.pitch, .roll = attitude.roll,
            .yaw = attitude.yaw, .pitch_rate = attitude.pitch_rate, .wheels = wheels,
            .target_pitch = controller.target_pitch, .velocity = controller.velocity,
            .duty = controller.duty
        };
        critical_section_exit(&lock);
        watchdog_update();
    }
}

// Core 0 runs the 5 ms balance loop. Core 1 runs everything slower: the serial
// console (USB and the glove's Wi-Fi bridge), the range sensor, the OLED and Wi-Fi.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/watchdog.h"
#include "pico/critical_section.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "balance.h"
#include "behavior.h"
#include "idle.h"
#include "homing.h"
#include "config.h"
#include "display.h"
#include "distance.h"
#include "encoder.h"
#include "estimator.h"
#include "eyes.h"
#include "motor.h"
#include "ota.h"
#include "safety.h"
#include "tuning.h"
#include "wireless.h"

typedef struct {  // Core 1 -> core 0.
    int mm;                  // Latest range, 0 = none.
    unsigned near_samples;   // Consecutive readings under 200 mm (max 2).
    bool use_range;          // Obstacle reactions on; "range" toggles it.
    uint32_t range_us, command_us;
    int command;             // Key of the latest movement command, 0 = none.
    int gear;                // Drive speed in steps of mspd; negative = reverse.
    float bow_deg;           // How far a bow leans; "bow <degrees> [ms]" sets it
    uint32_t bow_ms;         // and how long the nod takes.
    bool glove_fresh;        // A glove packet arrived within GLOVE_TIMEOUT_US.
    bool glove_rate_fresh;   // A glove packet arrived within GLOVE_RATE_TIMEOUT_US.
    glove_state_t glove;     // Latest glove data: arming and twist steering.
    bool glove_on;           // Glove twist steering and tilt driving; "glove" toggles.
    float glove_gain;        // Twist steering, wheel counts per degree; "gturn" sets it.
    float glove_drive_cps;   // Full-tilt speed; "gdrive" sets it, negative flips it.
    uint32_t arm_events;     // Glove arm presses (while linked) plus "arm".
    uint32_t disarm_events;  // "stop" or a lone space.
    uint32_t home_events;    // "home": mark this spot as home.
} inputs_t;

typedef struct {  // Core 0 -> core 1.
    robot_state_t state;
    motion_t motion;
    bool imu_fresh, arm_requested;
    float pitch, roll, yaw, pitch_rate;
    float target_pitch, velocity, duty;
    bool idling;
    homing_phase_t homing;
    float home_cm;           // Distance from home.
    idle_action_t idle;
    wheel_counts_t wheels;
    int look;                // Screen direction, -1 left or +1 right.
    bool squeeze_eyes, grumpy;
} telemetry_t;

static const char *const state_names[] = {"WAIT_UPRIGHT", "BALANCING", "FALLEN",
                                          "IMU_LOST", "LOOP_FAULT"};

// Core 1 does all its I/O outside this lock; it only guards the two copies.
static critical_section_t lock;
static inputs_t inputs;
static telemetry_t telemetry;
static bool ota_installed;  // This boot follows an OTA install.

// ---- Core 1: console -------------------------------------------------------

// Movement commands, as a word or a single key.
static const struct {
    const char *word;
    char key;
} commands[] = {
    {"forward", 'w'}, {"back", 's'}, {"backward", 's'}, {"left", 'a'}, {"right", 'd'},
    {"halt", 'x'}, {"circle", 'c'}, {"spin", 'p'}, {"wiggle", 'g'}, {"bow", 'b'},
    {"come", 'r'}, {"come back", 'r'},
};
#define COMMAND_COUNT (sizeof commands / sizeof commands[0])

static char command_key(const char *line)
{
    if (line[0] && !line[1] && strchr("wsadxcpgbr", line[0])) return line[0];
    for (unsigned i = 0; i < COMMAND_COUNT; ++i) {
        if (strcmp(line, commands[i].word) == 0) return commands[i].key;
    }
    return 0;
}

static const char *command_name(int key)
{
    for (unsigned i = 0; i < COMMAND_COUNT; ++i) {
        if (commands[i].key == key) return commands[i].word;
    }
    return "none";
}

static bool is_move(int key)
{
    return key == 'w' || key == 's' || key == 'a' || key == 'd';
}

static float gear_speed(int gear)
{
    const float speed = gear * tuning.move_speed;
    return fminf(fmaxf(speed, -MAX_DRIVE_CPS), MAX_DRIVE_CPS);
}

// Driving forward at this speed stops for anything closer: OBSTACLE_STOP_MM
// plus the distance it needs to brake at macc.
static float forward_stop_mm(float speed)
{
    return OBSTACLE_STOP_MM + 1000.0f * speed * speed / (2.0f * tuning.move_accel * COUNTS_PER_METER);
}

static robot_state_t robot_state;  // Core 1's copy, for refusing gears while not balancing.

// The 4 Hz status and 2 s pulse pause for 3 s after each command, so its reply
// stays on screen; "quiet" turns them off until sent again.
#define REPLY_HOLD_US 3000000u
static bool quiet;
static uint32_t hold_until;

static void handle_line(const char *line, inputs_t *in, uint32_t now, bool *fast_log)
{
    hold_until = now + REPLY_HOLD_US;
    if (strcmp(line, " ") == 0 || strcmp(line, "stop") == 0) {
        ++in->disarm_events;
        puts("disarmed");
    } else if (strcmp(line, "arm") == 0) {
        ++in->arm_events;
        puts("arm requested: hold it upright and still for 2 s");
    } else if (strcmp(line, "log") == 0) {
        *fast_log = !*fast_log;
        if (*fast_log) puts("ms,state,pitch,rate,target,velocity,duty");
    } else if (strcmp(line, "quiet") == 0) {
        quiet = !quiet;
        puts(quiet ? "quiet: status lines off (send quiet to resume)"
                   : "quiet off: status lines resume");
    } else if (strcmp(line, "home") == 0) {
        ++in->home_events;
        puts("home: this spot is home now (\"come\" returns here)");
    } else if (strcmp(line, "range") == 0) {
        in->use_range = !in->use_range;
        puts(in->use_range ? "range sensor on: obstacles stop and turn it"
                           : "range sensor off: no obstacle checks (reading still shown)");
    } else if (strcmp(line, "glove") == 0) {
        in->glove_on = !in->glove_on;
        puts(in->glove_on ? "glove on: twist to turn, tip fingers down/up to drive forward/back"
                          : "glove off: it ignores twists and tilts");
    } else if (strncmp(line, "gturn ", 6) == 0) {
        char *end;
        const float gain = strtof(line + 6, &end);
        if (end == line + 6 || *end || !(gain >= -30 && gain <= 30)) {
            puts("gturn: give -30 to 30 wheel counts per degree of twist, e.g. gturn 8");
            return;
        }
        in->glove_gain = gain;
        printf("gturn %.1f%s\n", (double)gain, gain == 0 ? " (twist steering off)" : "");
    } else if (strncmp(line, "gdrive ", 7) == 0) {
        char *end;
        const float cps = strtof(line + 7, &end);
        if (end == line + 7 || *end || !(fabsf(cps) <= MAX_DRIVE_CPS)) {
            printf("gdrive: give the full-tilt speed, -%d to %d counts/s, e.g. gdrive 300\n",
                   (int)MAX_DRIVE_CPS, (int)MAX_DRIVE_CPS);
            return;
        }
        in->glove_drive_cps = cps;
        printf("gdrive %.0f (%.1f cm/s at full tilt)%s\n", (double)cps,
               100.0f * fabsf(cps) / COUNTS_PER_METER, cps == 0 ? ", tilt driving off" : "");
    } else if (strcmp(line, "version") == 0) {
        puts("robot firmware built " __DATE__ " " __TIME__);
    } else if (strcmp(line, "help") == 0) {
        puts("arm | stop (or a lone space) | still | range | log | quiet | gains | version | help\n"
             "drive: forward (w) gears up, back (s) gears down then reverses;\n"
             "  left (a) right (d) steer; halt (x) stops; a drive ends 5 s after its last key\n"
             "also: circle (c) spin (p) wiggle (g) bow (b); bow <deg> [ms] sets its size\n"
             "come (r) turns to face home and drives there; home marks this spot (armed spot by default)\n"
             "glove toggles glove control: twist turns, fingers down/up drive forward/back;\n"
             "  gturn <n> sets how far a twist turns it, gdrive <counts/s> the full-tilt speed\n"
             "set a gain: <name> <value>, e.g. akp 0.06 (send gains for the names)\n"
             "tuning: save <result> | reject <result> | load | history [trial number]");
    } else if (strncmp(line, "bow ", 4) == 0) {
        // "bow <degrees> [ms]": the nod's size and, optionally, its length.
        char *end, *end_ms;
        const float deg = strtof(line + 4, &end);
        const long ms = *end ? strtol(end, &end_ms, 10) : (long)in->bow_ms;
        if (end == line + 4 || (*end && *end_ms) || !(deg >= 1 && deg <= BOW_MAX_DEG) ||
            ms < 300 || ms > 1500) {
            printf("bow: give 1 to %.0f degrees and optionally 300 to 1500 ms, e.g. bow 7 500\n",
                   (double)BOW_MAX_DEG);
            return;
        }
        in->bow_deg = deg;
        in->bow_ms = (uint32_t)ms;
        in->gear = 0;
        in->command = 'b';
        in->command_us = now;
        printf("command: bow, %.1f deg over %lu ms (later bows use these too)\n", deg,
               (unsigned long)in->bow_ms);
    } else if (command_key(line)) {
        // Forward and back shift gears; steering keeps the gear, and any other
        // command stops the drive.
        const int key = command_key(line);
        if ((key == 'w' || key == 's') && robot_state != BALANCING) {
            printf("not balancing (%s): arm it and wait for BALANCING, then shift\n",
                   state_names[robot_state]);
            return;
        }
        if (key == 'w' && in->gear < MAX_GEAR) ++in->gear;
        else if (key == 's' && in->gear > -MAX_REVERSE_GEAR) --in->gear;
        else if (key != 'w' && key != 's' && key != 'a' && key != 'd') in->gear = 0;
        in->command = key;
        in->command_us = now;
        if (key == 'w' || key == 's') {
            const float speed = gear_speed(in->gear);
            printf("command: %s, gear %d (%.0f counts/s, %.1f cm/s)\n", command_name(key),
                   in->gear, speed, 100.0f * speed / COUNTS_PER_METER);
        } else {
            printf("command: %s\n", command_name(key));
        }
    } else if (!tuning_command(line)) {
        printf("unknown: '%s' (send help)\n", line);
    }
}

// Lines end at CR/LF, or after 30 ms without a character for monitors set to
// "no line ending" (they send a whole line at once).
static void read_console(inputs_t *in, uint32_t now, bool *fast_log)
{
    static char line[96];  // Fits a tuning command and its observation.
    static bool overflow;
    static unsigned length;
    static uint32_t last_char_us;
    int c;
    while ((c = getchar_timeout_us(0)) >= 0) {
        last_char_us = now;
        if (c != '\r' && c != '\n') {
            if (length < sizeof line - 1) line[length++] = (char)c;
            else overflow = true;
            continue;
        }
        if (length) {
            line[length] = 0;
            if (overflow) puts("Command too long");
            else handle_line(line, in, now, fast_log);
            overflow = false;
            length = 0;
        }
    }
    if (length && now - last_char_us > 30000) {
        line[length] = 0;
        if (overflow) puts("Command too long");
        else handle_line(line, in, now, fast_log);
        overflow = false;
        length = 0;
    }
}

static bool robot_armed;  // Core 1's copy, for the arm/disarm button.

// Each glove button runs a console command. Button 1 toggles: stop when armed,
// arm otherwise. Presses made while the link was down are ignored, so an old
// press can never arm the robot later.
static const char *const button_commands[GLOVE_BUTTONS] = {
    NULL, "still", "wiggle", "home", "come", "spin", "circle", "halt"};

static void glove_buttons(inputs_t *in, uint32_t now, bool *fast_log)
{
    static bool have_baseline;
    static uint8_t baseline[GLOVE_BUTTONS];
    if (!in->glove_fresh) {
        have_baseline = false;
        return;
    }
    for (int i = 0; i < GLOVE_BUTTONS; ++i) {
        const uint8_t presses = in->glove.presses[i];
        if (have_baseline && presses != baseline[i]) {
            const char *command = i == 0 ? (robot_armed ? "stop" : "arm") : button_commands[i];
            printf("glove button %d: %s\n", i + 1, command);
            handle_line(command, in, now, fast_log);
        }
        baseline[i] = presses;
    }
    have_baseline = true;
}

static void print_status(const telemetry_t *t, int range_mm)
{
    printf("%s%s pitch_deg=%.2f roll_deg=%.2f yaw_deg=%.2f pitch_rate_dps=%.1f "
           "speed_cps=%.0f range_mm=%.0f duty=%.2f\n",
           state_names[t->state], t->arm_requested ? " (armed)" : "",
           t->imu_fresh ? t->pitch : NAN, t->imu_fresh ? t->roll : NAN,
           t->imu_fresh ? t->yaw : NAN, t->imu_fresh ? t->pitch_rate : NAN,
           t->velocity, range_mm > 0 ? (float)range_mm : NAN, t->duty);
}

// Every 2 s: the mode, the current command and every gain.
static void print_pulse(const inputs_t *in, const telemetry_t *t, uint32_t now)
{
    printf("-- mode %s", tuning.still ? "still" : "wander");
    if (t->idling) printf(" (idle: %s)", idle_name(t->idle));
    printf(" | command %s", command_name(in->command));
    const uint32_t age = now - in->command_us;
    if (is_move(in->command) && age < MOVE_MS * 1000u) {
        printf(", gear %d, %.1f s left", in->gear, (MOVE_MS * 1000u - age) / 1e6f);
    }
    printf("\n-- ");
    tuning_print();
}

static bool sleepy_face(const telemetry_t *t, bool resting, uint32_t now)
{
    static bool timing, asleep;
    static uint32_t quiet_since;
    static wheel_counts_t start;
    // Start each balancing session awake. The IMU latches pushes between OLED frames.
    if (t->state != BALANCING || t->grumpy) asleep = false;
    if (!resting || !t->imu_fresh || t->grumpy) {
        timing = false;
        return false;
    }
    if (!asleep) {
        // Allow about 1.5 cm of wheel travel for small balance corrections.
        if (!timing || llabs((long long)t->wheels.left - start.left) > 50 ||
                       llabs((long long)t->wheels.right - start.right) > 50) {
            start = t->wheels;
            quiet_since = now;
            timing = true;
        }
        asleep = now - quiet_since >= 30000000u;
    }
    return asleep;
}

// A shaken glove: one gyro axis swings past GLOVE_SHAKE_DPS one way, then
// the other, at least twice within GLOVE_SHAKE_WINDOW_US. Steering twists are
// far slower. The squeezed face then stays up for GLOVE_SHAKE_HOLD_US.
static bool glove_shaken(const inputs_t *in, uint32_t now)
{
    static int last_sign[3];
    static uint32_t last_flip[3], flips[3], shaken_us;
    static bool shaken;
    if (in->glove_fresh && in->glove.imu_ok) {
        for (int i = 0; i < 3; ++i) {
            const float rate = in->glove.gyro_dps[i];
            if (fabsf(rate) < GLOVE_SHAKE_DPS) continue;
            const int sign = rate > 0 ? 1 : -1;
            if (last_sign[i] && sign != last_sign[i]) {
                flips[i] = now - last_flip[i] < GLOVE_SHAKE_WINDOW_US ? flips[i] + 1 : 1;
                last_flip[i] = now;
                if (flips[i] >= 2) {
                    shaken = true;
                    shaken_us = now;
                }
            }
            last_sign[i] = sign;
        }
    }
    return shaken && now - shaken_us < GLOVE_SHAKE_HOLD_US;
}

// While resting, an uwu face now and then: UWU_MS long, after a random gap
// of UWU_GAP_MIN_MS to UWU_GAP_MAX_MS.
static bool uwu_time(bool resting, uint32_t now)
{
    static bool planned;
    static uint32_t at, rng;
    if (!resting) {
        planned = false;
        return false;
    }
    if (!planned) {
        if (!rng) rng = now | 1;
        rng ^= rng << 13, rng ^= rng >> 17, rng ^= rng << 5;  // xorshift32
        at = now + UWU_GAP_MIN_MS * 1000u + rng % ((UWU_GAP_MAX_MS - UWU_GAP_MIN_MS) * 1000u);
        planned = true;
    }
    const int32_t since = (int32_t)(now - at);
    if (since >= (int32_t)(UWU_MS * 1000u)) planned = false;
    return since >= 0 && since < (int32_t)(UWU_MS * 1000u);
}

static void draw_eyes(const telemetry_t *t, const inputs_t *in, uint32_t now, bool just_arrived)
{
    static int gaze;
    static unsigned idle_frame, sleep_frame, face_frame;
    ++face_frame;
    const bool shaken = glove_shaken(in, now);
    const int target = 12 * t->look;
    if (gaze < target) gaze += 3;
    if (gaze > target) gaze -= 3;
    bool returning = t->state == BALANCING &&
                     (t->homing == HOMING_TURN || t->homing == HOMING_DRIVE || just_arrived);
    bool disarmed = t->state == WAIT_UPRIGHT && !t->arm_requested;
    bool resting = t->state == BALANCING && !in->command && !t->look && t->motion == HOLD &&
                   !returning && (tuning.still || (t->idling && t->idle == IDLE_PAUSE));
    bool sleeping = sleepy_face(t, resting, now);
    if (!disarmed && !sleeping) sleep_frame = 0;
    if (t->state > BALANCING) {
        gaze = 0;
        eyes_status(2, 0);
        return;
    }
    if (shaken) {
        eyes_squeeze(face_frame / 3 % 2 ? 1 : -1);  // Sways with the shake.
        return;
    }
    if (disarmed || sleeping) {
        eyes_sleep(sleep_frame++, disarmed);
        return;
    }
    if (t->squeeze_eyes) {
        eyes_squeeze(t->look);
        return;
    }
    if (t->grumpy) {
        eyes_grumpy(gaze);
        return;
    }
    if (returning) {
        eyes_home(gaze);
        return;
    }
    int height = t->state == BALANCING ? 40 : 20;
    if (uwu_time(resting, now)) {
        eyes_uwu(face_frame);
        return;
    }
    if (resting) {
        eyes_idle(height, idle_frame++);
        return;
    }
    if (t->state == BALANCING && now / 100000 % 36 == 0) height = 4;
    eyes_status(height, gaze);
}

static void core1_main(void)
{
    flash_safe_execute_core_init();  // Lets core 0 write a disarmed tuning trial.
    display_init();
    const bool radio = wireless_init();

    inputs_t in = {.use_range = USE_RANGE_SENSOR, .bow_deg = BOW_DEG, .bow_ms = BOW_MS,
                   .glove_on = true, .glove_gain = GLOVE_STEER_GAIN,
                   .glove_drive_cps = GLOVE_DRIVE_CPS};
    bool ranging = false, fast_log = false, ota_note = ota_installed;
    const uint32_t boot_us = time_us_32();
    absolute_time_t range_retry = get_absolute_time();
    uint32_t last_range = 0, last_print = 0, last_frame = 0, last_pulse = 0;
    for (;;) {
        // Range sensor: restart it if it goes quiet for 0.5 s.
        if (!ranging && time_reached(range_retry)) {
            ranging = distance_init() == DISTANCE_OK && distance_start_continuous(0);
            range_retry = make_timeout_time_ms(2000);
            last_range = time_us_32();
        }
        const uint32_t now = time_us_32();
        distance_reading_t reading;
        if (ranging && now - last_range > 500000) {
            ranging = false;
            in.mm = 0;
            in.near_samples = 0;
            range_retry = make_timeout_time_ms(1000);
        } else if (ranging && distance_poll(&reading)) {
            int mm = distance_reading_valid(&reading) && reading.mm <= 2000 ? reading.mm : 0;
            last_range = in.range_us = now;
            in.mm = mm;
            in.near_samples = mm > 0 && mm < 200 ? (in.near_samples < 2 ? in.near_samples + 1 : 2) : 0;
        }

        read_console(&in, now, &fast_log);
        if (in.command && now - in.command_us >= MOVE_MS * 1000u + 100000u) {
            if (in.gear) puts("drive ended (5 s since the last key): gear 0");
            in.command = in.gear = 0;
        }
        const uint32_t glove_age = radio ? wireless_glove_age(&in.glove) : UINT32_MAX;
        in.glove_fresh = glove_age < GLOVE_TIMEOUT_US;
        in.glove_rate_fresh = glove_age < GLOVE_RATE_TIMEOUT_US;
        glove_buttons(&in, now, &fast_log);

        critical_section_enter_blocking(&lock);
        robot_state = telemetry.state;
        robot_armed = telemetry.arm_requested || telemetry.state == BALANCING;
        if (robot_state != BALANCING) in.gear = 0;  // Every drive starts in gear 0.
        inputs = in;
        const telemetry_t t = telemetry;
        critical_section_exit(&lock);

        // Say why a drive isn't moving: the range sensor overrides it.
        static bool was_blocked, was_backing;
        const float speed = gear_speed(in.gear);
        const int mm = in.use_range && now - in.range_us < 150000 ? in.mm : 0;
        const bool blocked = t.state == BALANCING && !tuning.still && speed > 0 &&
                             is_move(in.command) && mm > 0 && mm < forward_stop_mm(speed);
        if (blocked && !was_blocked) {
            printf("forward blocked: something at %d mm, gear %d needs %.0f mm clear\n", mm,
                   in.gear, forward_stop_mm(speed));
        }
        const bool backing = t.state == BALANCING && t.motion == BACK_UP;
        if (backing && !was_backing) printf("obstacle at %d mm: backing up and turning\n", mm);
        was_blocked = blocked;
        was_backing = backing;
        static homing_phase_t last_homing;
        static absolute_time_t arrival_until;
        if (t.homing != last_homing && t.homing != HOMING_OFF) {
            printf("come: %s (%.0f cm away)\n", homing_name(t.homing), t.home_cm);
            if (t.homing == HOMING_ARRIVED) arrival_until = make_timeout_time_ms(1200);
        }
        last_homing = t.homing;

        if (radio) {
            const robot_status_t status = {.state = t.state, .armed = t.arm_requested,
                                           .pitch_deg = t.pitch};
            wireless_set_status(&status);
        }
        if (now - last_frame >= 50000) {
            // A second "come" at home can go straight to ARRIVED again.
            bool recent_come = in.command == 'r' && now - in.command_us < 1200000u;
            bool just_arrived = t.homing == HOMING_ARRIVED && (!in.command || in.command == 'r') &&
                                (recent_come || !time_reached(arrival_until));
            draw_eyes(&t, &in, now, just_arrived);
            last_frame = now;
        }
        if (fast_log && now - last_print >= 20000) {
            printf("%lu,%d,%.2f,%.1f,%.2f,%.0f,%.3f\n", (unsigned long)(now / 1000),
                   (int)t.state, t.pitch, t.pitch_rate, t.target_pitch, t.velocity, t.duty);
            last_print = now;
        }
        const bool held = quiet || (int32_t)(hold_until - now) > 0;
        if (!fast_log && !held && now - last_print >= 250000) {
            print_status(&t, now - in.range_us < 150000 ? in.mm : 0);
            last_print = now;
        }
        if (!fast_log && !held && now - last_pulse >= 2000000) {
            print_pulse(&in, &t, now);
            last_pulse = now;
        }
        // Wait up to 30 s for the bridge to rejoin, so the note isn't lost.
        if (ota_note && (wireless_bridge_connected() || now - boot_us > 30000000u)) {
            puts("OTA flashed (built " __DATE__ " " __TIME__ ")");
            ota_note = false;
        }
        if (radio) wireless_flush();
        sleep_ms(5);
    }
}

// ---- Core 0: motion --------------------------------------------------------

// A turn measured by IMU yaw, for circle and spin.
typedef struct {
    bool active;
    float turned, last_yaw;  // Signed degrees turned since the start.
    uint32_t cmd_us, start_us;
} yaw_turn_t;

// Starts on each new `key` command; another command, one full turn or the
// timeout ends it. Returns true while it should keep turning.
static bool track_turn(yaw_turn_t *t, int key, const inputs_t *in, float yaw, uint32_t now,
                       uint32_t timeout_us)
{
    if (in->command == key && in->command_us != t->cmd_us) {
        *t = (yaw_turn_t){.active = true, .last_yaw = yaw, .cmd_us = in->command_us,
                          .start_us = now};
    } else if (in->command && in->command != key) {
        t->active = false;
    }
    if (t->active) {
        t->turned += remainderf(yaw - t->last_yaw, 360.0f);
        t->last_yaw = yaw;
        if (fabsf(t->turned) >= 360.0f || now - t->start_us > timeout_us) t->active = false;
    }
    return t->active;
}

typedef struct {
    behavior_t behavior;  // Obstacle reaction.
    float heading;        // Target left - right wheel count spread.
    yaw_turn_t circle, spin;
    idle_t idle;          // Wander mode with nothing else to do.
    homing_t homing;      // Position from home, and "come".
    uint32_t homing_cmd_us, home_events_seen;
    uint32_t glove_twist_us;  // Last glove twist or tilt past its deadband, 0 = none yet.
} drive_t;

typedef struct {
    float speed, turn, bow;  // For balance_step.
    int look;
    bool squeeze_eyes;
} motion_request_t;

// Turns the latest command, obstacle reaction and heading into a request.
static motion_request_t plan_motion(drive_t *d, const inputs_t *in, const attitude_t *a,
                                    wheel_counts_t wheels, float position, uint32_t now,
                                    float dt)
{
    // With the range sensor off, mm is 0: nothing blocks, backs up or stops a bow.
    const int mm = in->use_range && now - in->range_us < 150000 ? in->mm : 0;
    const uint32_t age = now - in->command_us;
    const int cmd = in->command;
    motion_request_t r = {0};

    // Glove gestures will become commands here. For now the glove only arms
    // the robot, and losing its link leaves the robot balancing in place.
    if (tuning.still) {
        d->behavior.motion = HOLD;  // Still mode ignores obstacles.
    } else if (cmd == 'x' && age < 400000) {
        d->behavior.motion = HOLD;
        d->behavior.responded = true;
    } else {
        behavior_step(&d->behavior, now, a->yaw, mm, in->use_range && in->near_samples >= 2);
    }

    int steer = 0;  // -1 left, +1 right.

    // Glove twist: the hand's yaw rate (left positive), ignored below the
    // deadband and when the packet is too old to trust its rate.
    float twist = 0;
    if (in->glove_on && in->glove_rate_fresh && in->glove.imu_ok &&
        fabsf(in->glove.gyro_dps[2]) > GLOVE_TWIST_DEADBAND_DPS) {
        twist = in->glove.gyro_dps[2];
        d->glove_twist_us = now ? now : 1;
    }
    // Glove tilt: fingers down drives forward, up drives back, from 0 at the
    // deadband to the gdrive speed at full tilt. A stale link stops it. The
    // glove's IMU sits turned 90 degrees, so its roll is the hand's pitch:
    // fingers down reads as negative roll.
    float glove_speed = 0;
    if (in->glove_on && in->glove_fresh && in->glove.imu_ok) {
        const float pitch = -in->glove.roll_deg;  // Positive = fingers down.
        const float over = (fabsf(pitch) - GLOVE_PITCH_DEADBAND_DEG) /
                           (GLOVE_PITCH_FULL_DEG - GLOVE_PITCH_DEADBAND_DEG);
        if (over > 0) {
            glove_speed = copysignf(fminf(over, 1.0f) * in->glove_drive_cps, pitch);
            d->glove_twist_us = now ? now : 1;
        }
    }
    const bool glove_steering = d->glove_twist_us && now - d->glove_twist_us < GLOVE_IDLE_HOLD_US;
    if (d->behavior.motion == BACK_UP) r.speed = -0.5f * MAX_SPEED_CPS;
    else if (d->behavior.motion == TURN) r.turn = TURN_DUTY;
    else if (cmd == 'g' && age < 900000) {
        r.squeeze_eyes = true;
        r.turn = (age / 150000) % 2 ? -TURN_DUTY : TURN_DUTY;
    }
    else if (cmd == 'b' && age < in->bow_ms * 1000u && (!in->use_range || mm >= 320)) {
        // A nod: lean forward, then back by the same amount, so the back half
        // brakes the roll the front half starts and it ends nearly stopped.
        r.bow = in->bow_deg * sinf(2 * 3.141593f * age / (in->bow_ms * 1000.0f));
    }
    else if (glove_speed != 0 && !(is_move(cmd) && age < MOVE_MS * 1000u)) {
        // Keyboard drives win while they last; otherwise the glove tilt drives.
        r.speed = glove_speed;
    }
    else if (is_move(cmd) && age < MOVE_MS * 1000u) {
        // Forward stops for an obstacle inside OBSTACLE_STOP_MM plus the
        // distance it needs to brake at macc, except in still mode.
        const float speed = gear_speed(in->gear);
        const bool blocked = !tuning.still && mm > 0 && mm < forward_stop_mm(speed);
        if (speed < 0 || !blocked) r.speed = speed;
        if (cmd == 'a') steer = -1;
        else if (cmd == 'd') steer = 1;
    }

    // Circle and spin: one full turn by IMU yaw (20 s and 8 s at most).
    const bool circling = track_turn(&d->circle, 'c', in, a->yaw, now, 20000000u);
    const bool spinning = track_turn(&d->spin, 'p', in, a->yaw, now, 8000000u);
    if (circling && d->behavior.motion == HOLD) {
        r.speed = tuning.circle_speed;
        r.turn = tuning.circle_turn;
    } else if (spinning && d->behavior.motion == HOLD) {
        r.turn = SPIN_TURN_DUTY;
        r.squeeze_eyes = true;
    }

    // Come back: track the position from home every step; "come" turns to face
    // home and drives there, any other command cancels it, "home" re-marks it.
    // Position is NAN until the filter has its first reading.
    if (in->home_events != d->home_events_seen) {
        d->home_events_seen = in->home_events;
        d->homing.tracking = false;
    }
    if (!isnan(position)) homing_track(&d->homing, position, a->yaw);
    if (cmd == 'r' && in->command_us != d->homing_cmd_us) {
        d->homing_cmd_us = in->command_us;
        homing_start(&d->homing, now, a->yaw);
    } else if (cmd && cmd != 'r' && homing_active(&d->homing)) {
        d->homing.phase = HOMING_OFF;
    }
    if (homing_active(&d->homing) && d->behavior.motion == HOLD) {
        homing_step(&d->homing, now, a->yaw, &r.speed, &r.turn);
        const bool blocked = !tuning.still && mm > 0 && mm < forward_stop_mm(r.speed);
        if (blocked) r.speed = 0;
    }
    const bool homing = homing_active(&d->homing);

    // Wander mode with no command, circle, return or obstacle reaction: idle.
    // Any of those ends it, and the next idle starts from wherever the robot is.
    if (IDLE_WANDER && !tuning.still && !cmd && !circling && !spinning && !homing && !glove_steering &&
        d->behavior.motion == HOLD && !isnan(position)) {
        idle_step(&d->idle, now, position, a->yaw, tuning.move_speed, &r.speed, &r.turn);
        r.squeeze_eyes = d->idle.action == IDLE_WIGGLE && r.turn != 0;
    } else {
        d->idle.started = false;
    }

    // Front-facing display: robot-left is screen-right. Read the deliberate
    // turn before heading hold adds its small straight-line corrections.
    r.look = -steer;
    if (twist > 0) r.look = 1;  // Hand twisting left: look screen-right (robot-left).
    if (twist < 0) r.look = -1;
    if (r.turn > 0.01f) r.look = -1;
    if (r.turn < -0.01f) r.look = 1;

    // Heading: left/right move the target spread at turn_rate and the wheels
    // follow it; otherwise it holds, so motor mismatch can't rotate the robot.
    const float spread = (float)(wheels.left - wheels.right);
    if (r.turn != 0) {
        d->heading = spread;  // Fixed-duty turns: spin, wiggle, circle, obstacle.
    } else {
        // Keys can lead the wheels by 100 counts (no wind-up). A glove twist
        // adds its whole angle, up to GLOVE_MAX_LEAD_COUNTS, so a quick twist
        // still finishes its turn after the hand stops. Left twist lowers it.
        const float key_limit = fmaxf(100.0f, fabsf(d->heading - spread));
        float lead = d->heading + steer * tuning.turn_rate * dt - spread;
        lead = fminf(fmaxf(lead, -key_limit), key_limit);
        lead -= twist * in->glove_gain * dt;
        lead = fminf(fmaxf(lead, -GLOVE_MAX_LEAD_COUNTS), GLOVE_MAX_LEAD_COUNTS);
        d->heading = spread + lead;
        r.turn = fminf(fmaxf(tuning.heading_kp * (d->heading - spread), -0.15f), 0.15f);
        if (steer && tuning.heading_kp == 0) r.turn = steer * TURN_DUTY;
    }
    return r;
}

// ---- Core 0: balance loop --------------------------------------------------

int main(void)
{
    motor_init();
    stdio_init_all();  // On core 0, which owns the SDK's default alarm pool.
    encoder_init();    // Before core 1 starts Wi-Fi: the encoder PIO program needs address 0.
    critical_section_init(&lock);
    tuning_init();
    ota_installed = ota_just_installed();
    multicore_launch_core1(core1_main);
    flash_safe_execute_core_init();  // Lets core 1 pause this core to write an OTA image.

    attitude_t attitude = {0};
    balance_t controller = {0};
    drive_t drive = {0};
    uint32_t grumpy_left_us = 0;
    safety_t safety = {0};
    bool imu_ready = false;
    absolute_time_t imu_retry = get_absolute_time();
    uint32_t arm_events_seen = 0, disarm_events_seen = 0, ota_ready_since = 0;
    if (watchdog_enable_caused_reboot()) safety.state = LOOP_FAULT;
    watchdog_enable(100, true);
    wheel_counts_t previous = encoder_counts();
    uint32_t last = time_us_32();
    absolute_time_t next = get_absolute_time();
    for (;;) {
        if (!imu_ready && safety.state == WAIT_UPRIGHT && time_reached(imu_retry)) {
            // IMU start-up can take seconds; the motors are off in WAIT_UPRIGHT.
            watchdog_disable();
            imu_ready = estimator_start();
            if (!ota_in_progress()) watchdog_enable(100, true);
            imu_retry = make_timeout_time_ms(2000);
            last = time_us_32();
            next = get_absolute_time();
        }
        next = delayed_by_us(next, CONTROL_PERIOD_US);
        sleep_until(next);
        const uint32_t now = time_us_32();
        const uint32_t elapsed = now - last;
        last = now;
        const bool late = elapsed > 3 * CONTROL_PERIOD_US;
        if (late) next = get_absolute_time();
        const float dt = fmaxf(elapsed, 1) * 1e-6f;

        if (imu_ready) imu_ready = estimator_poll(&attitude);
        const bool fresh = attitude.valid && time_us_32() - attitude.received_us < 35000;
        const wheel_counts_t wheels = encoder_counts();
        const bool wheels_still = wheels.left == previous.left && wheels.right == previous.right;
        previous = wheels;
        critical_section_enter_blocking(&lock);
        const inputs_t in = inputs;
        critical_section_exit(&lock);

        // OTA: core 1 pauses this core while writing flash, so the watchdog
        // stays off; once the image is verified, install it.
        if (ota_in_progress()) watchdog_disable();
        if (ota_ready()) {
            if (!ota_ready_since) ota_ready_since = now;
            else if (now - ota_ready_since > 300000) {  // Give core 1 time to reply first.
                motor_drive(0, 0);
                ota_apply();
            }
        }

        const bool arm_press = in.arm_events != arm_events_seen && !ota_in_progress();
        const bool disarm = in.disarm_events != disarm_events_seen;
        arm_events_seen = in.arm_events;
        disarm_events_seen = in.disarm_events;
        safety_step(&safety, now, fresh, &attitude, wheels_still, late, arm_press, disarm);
        ota_set_armed(safety.state == BALANCING || safety.arm_requested);

        motion_request_t r = {0};
        if (safety.state == BALANCING) {
            r = plan_motion(
                &drive, &in, &attitude, wheels, controller.started ? controller.position : NAN,
                now, dt);
            // Encoders read the wheel relative to the body, so body tilt looks
            // like rolling. Adding pitch gives the wheel's turn against the ground.
            const float ground = 0.5f * ((float)wheels.left + (float)wheels.right) +
                                 attitude.pitch * (COUNTS_PER_WHEEL_TURN / 360.0f);
            const float accel = now - attitude.accel_us < 20000
                ? tuning.kf_accel_sign * attitude.accel_forward * COUNTS_PER_METER : 0.0f;
            balance_step(&controller, dt, ground, accel, attitude.pitch, attitude.pitch_rate,
                         r.speed, r.turn, r.bow);
            motor_drive(controller.left, controller.right);
        } else {
            motor_drive(0, 0);
            controller = (balance_t){0};
            drive.circle.active = drive.spin.active = false;
            drive.idle.started = false;
            drive.homing.tracking = false;  // Home is where it's next armed.
            drive.homing.phase = HOMING_OFF;
            drive.heading = (float)(wheels.left - wheels.right);
        }

        // Latch brief bumps at the IMU rate so they survive until an OLED frame.
        // A wiggle or spin can jolt the IMU. Keep its squeezed face throughout.
        if (!fresh || safety.state > BALANCING || r.squeeze_eyes) grumpy_left_us = 0;
        else if (time_us_32() - attitude.accel_us < 20000 &&
                 attitude.accel_magnitude_sq > 2.5f * 2.5f) grumpy_left_us = 800000;
        else grumpy_left_us = grumpy_left_us > elapsed ? grumpy_left_us - elapsed : 0;

        critical_section_enter_blocking(&lock);
        telemetry = (telemetry_t){
            .state = safety.state, .motion = drive.behavior.motion,
            .imu_fresh = fresh, .arm_requested = safety.arm_requested,
            .pitch = attitude.pitch, .roll = attitude.roll, .yaw = attitude.yaw,
            .pitch_rate = attitude.pitch_rate, .target_pitch = controller.target_pitch,
            .velocity = controller.velocity, .duty = controller.duty,
            .idling = safety.state == BALANCING && drive.idle.started,
            .idle = drive.idle.action,
            .wheels = wheels, .look = r.look, .squeeze_eyes = r.squeeze_eyes,
            .grumpy = grumpy_left_us > 0,
            .homing = drive.homing.phase,
            .home_cm = 100.0f * homing_distance(&drive.homing) / COUNTS_PER_METER,
        };
        critical_section_exit(&lock);
        tuning_service(safety.state != BALANCING && !safety.arm_requested, ota_in_progress());
        watchdog_update();
    }
}

#include "tuning.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "hardware/watchdog.h"
#include "pico/sem.h"
#include "tuning_store.h"

volatile tuning_t tuning = {
    .angle_kp = ANGLE_KP, .angle_ki = ANGLE_KI, .angle_kd = ANGLE_KD,
    .speed_kp = SPEED_KP, .speed_ki = SPEED_KI,
    .position_kp = POSITION_KP, .still_position_kp = STILL_POSITION_KP,
    .trim_deg = UPRIGHT_TRIM_DEG, .max_lean_deg = MAX_LEAN_DEG,
    .deadband = MOTOR_DEADBAND, .max_duty = MAX_DUTY,
    .heading_kp = HEADING_KP, .circle_speed = CIRCLE_SPEED_CPS, .circle_turn = CIRCLE_TURN_DUTY,
    .move_speed = MOVE_SPEED_CPS, .move_accel = MOVE_ACCEL_CPS2, .turn_rate = TURN_RATE_CPS,
    .kf_accel_sign = IMU_ACCEL_SIGN, .kf_accel_noise = KF_ACCEL_NOISE,
    .kf_encoder_noise = KF_ENCODER_NOISE, .speed_ff = SPEED_FF,
};

static const struct {
    const char *name;
    volatile float *value;
    float min, max;
} params[] = {
    {"akp", &tuning.angle_kp, 0, 1},          {"aki", &tuning.angle_ki, 0, 1},
    {"akd", &tuning.angle_kd, 0, 0.1f},       {"skp", &tuning.speed_kp, 0, 0.1f},
    {"ski", &tuning.speed_ki, 0, 0.1f},       {"pkp", &tuning.position_kp, 0, 10},
    {"spkp", &tuning.still_position_kp, 0, 10},
    {"trim", &tuning.trim_deg, -10, 10},      {"lean", &tuning.max_lean_deg, 0, 15},
    {"dead", &tuning.deadband, 0, 0.4f},      {"max", &tuning.max_duty, 0, MAX_DUTY},
    {"hkp", &tuning.heading_kp, 0, 0.01f},    {"cspd", &tuning.circle_speed, 0, MAX_DRIVE_CPS},
    {"ctrn", &tuning.circle_turn, 0, 0.3f},   {"mspd", &tuning.move_speed, 0, 600},
    {"macc", &tuning.move_accel, 10, 3000},   {"trate", &tuning.turn_rate, 0, 1000},
    {"kacc", &tuning.kf_accel_sign, -1, 1},   {"kq", &tuning.kf_accel_noise, 0.01f, 20},
    {"kr", &tuning.kf_encoder_noise, 0.1f, 50},
    {"kv", &tuning.speed_ff, 0, 0.001f},
};
#define PARAM_COUNT (sizeof params / sizeof params[0])
_Static_assert(PARAM_COUNT == TUNING_GAIN_COUNT, "Update tuning journal format for new gains");

static float accepted[TUNING_GAIN_COUNT];
static semaphore_t request, complete;
static tuning_trial_t trial;
static enum { SAVE, REJECT, RESTORE } action;
static const char *result;

static void apply_accepted(void)
{
    for (unsigned i = 0; i < PARAM_COUNT; ++i) *params[i].value = accepted[i];
}

void tuning_init(void)
{
    sem_init(&request, 0, 1);
    sem_init(&complete, 0, 1);
    const tuning_trial_t *last = tuning_store_find(0);
    const float *saved = last ? (last->accepted ? last->tested : last->before) : NULL;
    for (unsigned i = 0; saved && i < PARAM_COUNT; ++i) {
        if (!isfinite(saved[i]) || saved[i] < params[i].min || saved[i] > params[i].max) saved = NULL;
    }
    for (unsigned i = 0; i < PARAM_COUNT; ++i) accepted[i] = saved ? saved[i] : *params[i].value;
    apply_accepted();
}

// Core 1 waits for the result, so it cannot change gains or begin an OTA
// transaction during this operation. Core 0 owns arming, motors and watchdog.
void tuning_service(bool disarmed, bool updating)
{
    if (!sem_try_acquire(&request)) return;
    result = NULL;
    if (!disarmed || updating) {
        result = "tuning: stop the robot and finish any OTA update first";
    } else if (action == RESTORE) {
        apply_accepted();
    } else {
        // Allow time for sector erase and multicore flash lockout.
        watchdog_enable(2000, true);
        bool ok = tuning_store_append(&trial);
        watchdog_enable(100, true);
        if (ok) {
            if (action == SAVE) memcpy(accepted, trial.tested, sizeof accepted);
            else apply_accepted();
        } else {
            result = "tuning: flash write failed; check history before retrying";
        }
    }
    sem_release(&complete);
}

static void print_trial(uint32_t id)
{
    const tuning_trial_t *entry = tuning_store_find(id);
    if (!entry) {
        puts("No matching tuning trial in flash");
        return;
    }
    printf("Trial %lu %s (%s): %s\n", (unsigned long)entry->id,
           entry->accepted ? "saved" : "rejected", entry->still ? "still" : "wander", entry->note);
    for (unsigned i = 0; i < PARAM_COUNT; ++i) {
        if (entry->before[i] != entry->tested[i]) {
            printf("  %s %.6g -> %.6g\n", params[i].name, entry->before[i], entry->tested[i]);
        }
    }
}

static void finish_trial(const char *line)
{
    if (strcmp(line, "load") == 0) {
        action = RESTORE;
    } else {
        action = line[0] == 's' ? SAVE : REJECT;
        const char *note = strchr(line, ' ');
        while (note && *note == ' ') ++note;
        if (!note || !*note || strlen(note) >= sizeof trial.note) {
            printf("Use %s <observed result, 1-%u characters>\n",
                   action == SAVE ? "save" : "reject", (unsigned)sizeof trial.note - 1);
            return;
        }
        trial = (tuning_trial_t){.accepted = action == SAVE, .still = tuning.still};
        strcpy(trial.note, note);
        memcpy(trial.before, accepted, sizeof accepted);
        for (unsigned i = 0; i < PARAM_COUNT; ++i) trial.tested[i] = *params[i].value;
        const tuning_trial_t *last = tuning_store_find(0);
        if (last && !memcmp(trial.tested, accepted, sizeof accepted) &&
            last->accepted == trial.accepted && last->still == trial.still && !strcmp(last->note, note)) {
            print_trial(0);  // Repeated command after a lost console reply.
            return;
        }
    }
    sem_release(&request);
    sem_acquire_blocking(&complete);
    if (result) puts(result);
    else if (action == RESTORE) puts("Restored last good gains");
    else print_trial(0);
}

void tuning_print(void)
{
    printf("still %d  ", tuning.still);
    for (unsigned i = 0; i < PARAM_COUNT; ++i) {
        printf("%s %.4g%s", params[i].name, *params[i].value,
               i + 1 < PARAM_COUNT ? "  " : "\n");
    }
}

bool tuning_command(const char *line)
{
    if (!strcmp(line, "load") || !strcmp(line, "save") || !strncmp(line, "save ", 5) ||
        !strcmp(line, "reject") || !strncmp(line, "reject ", 7)) {
        finish_trial(line);
        return true;
    }
    if (!strcmp(line, "history")) {
        print_trial(0);
        return true;
    }
    if (!strncmp(line, "history ", 8)) {
        char *end;
        unsigned long id = strtoul(line + 8, &end, 10);
        if (*end || !id) puts("Use history <trial number>");
        else print_trial(id);
        return true;
    }
    if (strcmp(line, "gains") == 0) {
        tuning_print();
        return true;
    }
    if (strcmp(line, "still") == 0) {
        tuning.still = !tuning.still;
        puts(tuning.still ? "still mode on: holds its spot" : "still mode off: wanders");
        return true;
    }
    for (unsigned i = 0; i < PARAM_COUNT; ++i) {
        size_t n = strlen(params[i].name);
        if (strncmp(line, params[i].name, n) != 0 || line[n] != ' ') continue;
        char *end;
        float v = strtof(line + n + 1, &end);
        if (end == line + n + 1 || !isfinite(v)) return false;
        const float previous = *params[i].value;
        *params[i].value = fminf(fmaxf(v, params[i].min), params[i].max);
        printf("%s = %.4g (was %.4g, live)\n", params[i].name, *params[i].value, previous);
        return true;
    }
    return false;
}

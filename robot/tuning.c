#include "tuning.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

volatile tuning_t tuning = {
    .angle_kp = ANGLE_KP, .angle_ki = ANGLE_KI, .angle_kd = ANGLE_KD,
    .speed_kp = SPEED_KP, .speed_ki = SPEED_KI,
    .position_kp = POSITION_KP, .still_position_kp = STILL_POSITION_KP,
    .trim_deg = UPRIGHT_TRIM_DEG, .max_lean_deg = MAX_LEAN_DEG,
    .deadband = MOTOR_DEADBAND, .max_duty = MAX_DUTY,
    .heading_kp = HEADING_KP, .circle_speed = CIRCLE_SPEED_CPS, .circle_turn = CIRCLE_TURN_DUTY,
    .move_speed = MOVE_SPEED_CPS, .move_accel = MOVE_ACCEL_CPS2, .turn_rate = TURN_RATE_CPS,
    .kf_accel_sign = IMU_ACCEL_SIGN, .kf_accel_noise = KF_ACCEL_NOISE,
    .kf_encoder_noise = KF_ENCODER_NOISE,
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
    {"hkp", &tuning.heading_kp, 0, 0.01f},    {"cspd", &tuning.circle_speed, 0, 600},
    {"ctrn", &tuning.circle_turn, 0, 0.3f},   {"mspd", &tuning.move_speed, 0, 600},
    {"macc", &tuning.move_accel, 10, 3000},   {"trate", &tuning.turn_rate, 0, 1000},
    {"kacc", &tuning.kf_accel_sign, -1, 1},   {"kq", &tuning.kf_accel_noise, 0.01f, 20},
    {"kr", &tuning.kf_encoder_noise, 0.1f, 50},
};
#define PARAM_COUNT (sizeof params / sizeof params[0])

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
        *params[i].value = fminf(fmaxf(v, params[i].min), params[i].max);
        printf("%s = %.4g\n", params[i].name, *params[i].value);
        return true;
    }
    return false;
}

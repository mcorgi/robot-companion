#pragma once

#include <stdbool.h>

// Balance gains, changeable over serial while the robot runs. Core 1 writes
// single floats; core 0 reads them each tick.
typedef struct {
    float angle_kp, angle_ki, angle_kd;
    float speed_kp, speed_ki, position_kp, still_position_kp;
    float trim_deg, max_lean_deg, deadband, max_duty;
    float heading_kp, circle_speed, circle_turn;
    float move_speed, move_accel, turn_rate;            // forward/back/left/right
    float kf_accel_sign, kf_accel_noise, kf_encoder_noise;
    bool still;  // Still mode: hold position, ignore obstacles.
} tuning_t;

extern volatile tuning_t tuning;

// Handles "name value" (sets a gain), "gains" (prints them all) and "still"
// (toggles still mode). Returns false if the line is none of these.
bool tuning_command(const char *line);
void tuning_print(void);

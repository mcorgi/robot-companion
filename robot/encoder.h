#pragma once

#include <stdint.h>

typedef struct { int32_t left, right; } wheel_counts_t;

void encoder_init(void);
wheel_counts_t encoder_counts(void);

#pragma once

#include <stdbool.h>

// Millimetres, 0 for invalid range, -1 while waiting, -2 on a bus error.
bool distance_init(void);
int distance_poll(void);

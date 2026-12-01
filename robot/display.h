#ifndef ROBOT_DISPLAY_H
#define ROBOT_DISPLAY_H

#include <stdbool.h>

#define DISPLAY_WIDTH 128
#define DISPLAY_HEIGHT 64

void display_init(void);
void display_clear(void);
void display_set_pixel(int x, int y, bool on);
void display_show(void);

#ifdef OLED_DIAGNOSTIC
void display_diagnostic_all_on(bool on);
#endif

#endif

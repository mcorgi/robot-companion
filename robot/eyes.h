#ifndef ROBOT_EYES_H
#define ROBOT_EYES_H

#include <stdbool.h>

void eyes_status(int height, int gaze);
void eyes_idle(int height, unsigned frame);    // Wander at rest: looks around.
void eyes_steady(int height, unsigned frame);  // Still at rest: centred, slow blink.
void eyes_sleep(unsigned frame, bool disarmed);
void eyes_home(int gaze);
void eyes_squeeze(int sway);
void eyes_grumpy(int gaze);
void eyes_uwu(unsigned frame);

#endif

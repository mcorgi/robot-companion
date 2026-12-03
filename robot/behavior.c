#include "behavior.h"

#include <math.h>

void behavior_step(behavior_t *b, uint32_t now, float yaw, int range_mm,
                   bool confirmed_near)
{
    if (range_mm <= 0) {
        b->motion = HOLD;
        return;
    }
    switch (b->motion) {
    case HOLD:
        if (range_mm >= 320) b->responded = false;
        if (confirmed_near && !b->responded) {
            b->responded = true;
            b->motion = BACK_UP;
            b->start_us = now;
        }
        break;
    case BACK_UP:
        if (now - b->start_us >= 450000) {
            b->motion = TURN;
            b->start_us = now;
            b->start_yaw = yaw;
        }
        break;
    case TURN:
        if (fabsf(remainderf(yaw - b->start_yaw, 360.0f)) >= 85.0f ||
            now - b->start_us >= 1500000) b->motion = HOLD;
        break;
    }
}

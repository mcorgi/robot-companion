// Animation adapted from Intellar's oled_eye_display (MIT).
// See LICENSE-intellar for the copyright and license notice.
#include "eyes.h"

#include "pico/stdlib.h"

#include "display.h"

enum {
    EYE_WIDTH = 40,
    EYE_HEIGHT = 40,
    EYE_SPACING = 10,
    CORNER_RADIUS = 10,
};

typedef struct {
    int x;
    int y;
    int width;
    int height;
} eye_t;

static eye_t left_eye;
static eye_t right_eye;
static int corner_radius;

static int min_int(int a, int b)
{
    return a < b ? a : b;
}

static void draw_eye(const eye_t *eye)
{
    const int limit = min_int(eye->width, eye->height) / 2 - 1;
    const int radius = min_int(corner_radius, limit);
    const int left = eye->x - eye->width / 2;
    const int top = eye->y - eye->height / 2;

    for (int y = 0; y < eye->height; ++y) {
        const int row_edge = min_int(y, eye->height - 1 - y);
        const int dy = radius - min_int(radius, row_edge);
        for (int x = 0; x < eye->width; ++x) {
            const int column_edge = min_int(x, eye->width - 1 - x);
            const int dx = radius - min_int(radius, column_edge);
            const int outer = dx > dy ? dx : dy;

            // Midpoint-circle rounding for the Adafruit GFX silhouette.
            if (outer == 0 || dx * dx + dy * dy < radius * radius + outer) {
                display_set_pixel(left + x, top + y, true);
            }
        }
    }
}

static void show_face(void)
{
    // Two tiny diagonal strokes on each cheek, fixed below the moving eyes.
    for (int side = -1; side <= 1; side += 2) {
        for (int i = 0; i < 3; ++i) {
            int x = DISPLAY_WIDTH / 2 + side * (37 + i);
            display_set_pixel(x, 56 - i, true);
            display_set_pixel(x + side * 4, 56 - i, true);
        }
    }
    display_show();
}

static void reset_eyes(void)
{
    const int center = DISPLAY_WIDTH / 2;
    const int offset = (EYE_WIDTH + EYE_SPACING) / 2;
    left_eye = (eye_t){center - offset, DISPLAY_HEIGHT / 2, EYE_WIDTH, EYE_HEIGHT};
    right_eye = (eye_t){center + offset, DISPLAY_HEIGHT / 2, EYE_WIDTH, EYE_HEIGHT};
    corner_radius = CORNER_RADIUS;
}

static void set_height(int height, int min_height)
{
    left_eye.height = height;
    right_eye.height = height;
    corner_radius = 1 + (height - min_height) * (CORNER_RADIUS - 1) /
                            (EYE_HEIGHT - min_height);
}

static void show_pair(void)
{
    display_clear();
    draw_eye(&left_eye);
    draw_eye(&right_eye);
    show_face();
}

void eyes_status(int height, int gaze)
{
    reset_eyes();
    set_height(height, 2);
    left_eye.x += gaze;
    right_eye.x += gaze;
    show_pair();
}

void eyes_idle(int height, unsigned frame)
{
    // Look around together, reversing the glances every five seconds at 20 Hz.
    static const struct { unsigned frame; int x, y; } poses[] = {
        {0, 0, 0}, {12, 0, 0}, {16, 10, -3}, {34, 10, -3},
        {40, -8, 1}, {58, -8, 1}, {63, 0, 0}, {100, 0, 0},
    };
    unsigned beat = frame % 100;
    int side = (frame / 100) % 2 ? -1 : 1;
    unsigned i = 1;
    while (beat > poses[i].frame) ++i;
    int elapsed = (int)(beat - poses[i - 1].frame);
    int span = (int)(poses[i].frame - poses[i - 1].frame);
    int x = poses[i - 1].x + (poses[i].x - poses[i - 1].x) * elapsed / span;
    int y = poses[i - 1].y + (poses[i].y - poses[i - 1].y) * elapsed / span;

    reset_eyes();
    // Blink together during the center pause: half, closed, closed, half.
    if (beat >= 70 && beat <= 73) {
        height = (beat == 70 || beat == 73) ? (height + 2) / 2 : 2;
    }
    set_height(height, 2);
    left_eye.x += side * x;
    right_eye.x += side * x;
    left_eye.y += y;
    right_eye.y += y;
    show_pair();
}

// Still mode at rest: calm and centred, no glances, one slow blink every
// 4 s at 20 Hz (half, closed, closed, closed, half).
void eyes_steady(int height, unsigned frame)
{
    const unsigned beat = frame % 80;
    if (beat <= 4) height = (beat == 0 || beat == 4) ? (height + 2) / 2 : 2;
    reset_eyes();
    set_height(height, 2);
    show_pair();
}

static void stroke_dot(int x, int y)
{
    for (int dx = -2; dx <= 2; ++dx) {
        int half = (dx == -2 || dx == 2) ? 1 : 2;
        for (int dy = -half; dy <= half; ++dy) {
            display_set_pixel(x + dx, y + dy, true);
        }
    }
}

void eyes_sleep(unsigned frame, bool disarmed)
{
    // While balancing, droop over one second. Disarmed eyes start fully closed.
    if (!disarmed) {
        if (frame < 20) {
            eyes_status(EYE_HEIGHT - (EYE_HEIGHT - 3) * (int)frame / 19, 0);
            return;
        }
        frame -= 20;
    }
    reset_eyes();
    display_clear();
    int beat = (int)(frame % 80);
    int rise = min_int(beat, 80 - beat) / 16;
    for (int dx = -14; dx <= 14; ++dx) {
        int y = 36 - rise - dx * dx / 48;
        for (int dy = 0; dy < 3; ++dy) {
            display_set_pixel(left_eye.x + dx, y + dy, true);
            display_set_pixel(right_eye.x + dx, y + dy, true);
        }
    }
    // A little Z drifts up and away, then disappears for the end of the breath.
    if (beat < 64) {
        int x = 107 + beat / 16;
        int y = 20 - beat / 8;
        for (int i = 0; i < 6; ++i) {
            display_set_pixel(x + i, y, true);
            display_set_pixel(x + 5 - i, y + i, true);
            display_set_pixel(x + i, y + 5, true);
        }
    }
    show_face();
}

void eyes_home(int gaze)
{
    reset_eyes();
    display_clear();
    for (int dx = -14; dx <= 14; ++dx) {
        int distance = dx < 0 ? -dx : dx;
        int y = 23 + distance * 3 / 4;
        stroke_dot(left_eye.x + gaze + dx, y);
        stroke_dot(right_eye.x + gaze + dx, y);
    }
    show_face();
}

// Each half is a thick diagonal with a rounded tip. Tilt the pair with
// the current wiggle beat so the squeeze reads even on the small OLED.
void eyes_squeeze(int sway)
{
    reset_eyes();
    display_clear();
    for (int side = -1; side <= 1; side += 2) {
        const int x = (side < 0 ? left_eye.x : right_eye.x) + 2 * sway;
        const int y = DISPLAY_HEIGHT / 2 + 2 * side * sway;
        for (int i = 0; i <= 22; ++i) {
            const int px = x + side * (i - 11);
            stroke_dot(px, y + i / 2);
            stroke_dot(px, y - i / 2);
        }
    }
    show_face();
}

void eyes_grumpy(int gaze)
{
    reset_eyes();
    set_height(32, 2);
    display_clear();
    for (int side = -1; side <= 1; side += 2) {
        eye_t eye = side < 0 ? left_eye : right_eye;
        eye.x += gaze;
        draw_eye(&eye);
        // Eyelids slope down toward the nose; keep the rounded lower cheeks.
        for (int i = 0; i < eye.width; ++i) {
            const int x = eye.x - eye.width / 2 + i;
            const int inward = side < 0 ? i : eye.width - 1 - i;
            for (int y = 0; y < 3 + inward / 3; ++y) {
                display_set_pixel(x, eye.y - eye.height / 2 + y, false);
            }
        }
    }
    show_face();
}

// "u w u": each eye is a thick U, with a small w mouth between them. The
// face bobs one pixel every half second.
void eyes_uwu(unsigned frame)
{
    reset_eyes();
    display_clear();
    const int bob = (frame / 10) % 2;
    for (int side = -1; side <= 1; side += 2) {
        const int cx = side < 0 ? left_eye.x : right_eye.x;
        const int top = 16 + bob, bottom = 30 + bob, radius = 11;
        for (int y = top; y <= bottom; ++y) {
            stroke_dot(cx - radius, y);
            stroke_dot(cx + radius, y);
        }
        for (int dx = -radius; dx <= radius; ++dx) {
            // Lower half circle: y = bottom + sqrt(r^2 - dx^2), integer search.
            int dy = 0;
            while ((dy + 1) * (dy + 1) + dx * dx <= radius * radius) ++dy;
            stroke_dot(cx + dx, bottom + dy);
        }
    }
    // The w: two small v's side by side, 2 pixels thick.
    const int mx = DISPLAY_WIDTH / 2, my = 44 + bob;
    for (int i = 0; i <= 5; ++i) {
        for (int t = 0; t < 2; ++t) {
            display_set_pixel(mx - 10 + i, my + i + t, true);
            display_set_pixel(mx - i, my + i + t, true);
            display_set_pixel(mx + i, my + i + t, true);
            display_set_pixel(mx + 10 - i, my + i + t, true);
        }
    }
    show_face();
}

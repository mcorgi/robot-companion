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
    FRAME_MS = 25,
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
static uint32_t random_state = 1;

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

static void show_frame(void)
{
    // Approximate the Nano's 400 kHz I2C full-frame cadence over faster SPI.
    const absolute_time_t next = make_timeout_time_ms(FRAME_MS);
    display_show();
    sleep_until(next);
}

static void draw_frame(void)
{
    display_clear();
    draw_eye(&left_eye);
    draw_eye(&right_eye);
    show_frame();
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

void eyes_status(int height, int gaze)
{
    reset_eyes();
    set_height(height, 2);
    left_eye.x += gaze;
    right_eye.x += gaze;
    display_clear();
    draw_eye(&left_eye);
    draw_eye(&right_eye);
    display_show();
}

static void sleeping_eyes(void)
{
    reset_eyes();
    left_eye.height = 2;
    right_eye.height = 2;
    corner_radius = 0;
    draw_frame();
}

static void wake_up(void)
{
    reset_eyes();
    for (int height = 2; height <= EYE_HEIGHT; height += 2) {
        set_height(height, 2);
        draw_frame();
    }
}

static void blink(void)
{
    static const int steps[] = {1, 2, 3, 2, 1, 0};
    reset_eyes();
    for (size_t i = 0; i < sizeof steps / sizeof steps[0]; ++i) {
        const int step = steps[i];
        set_height(EYE_HEIGHT - 12 * step, 4);
        left_eye.width = EYE_WIDTH + 3 * step;
        right_eye.width = left_eye.width;
        draw_frame();
        sleep_ms(1);
    }
    reset_eyes();
    draw_frame();
}

static void move_big_eye(int direction)
{
    reset_eyes();
    eye_t *growing_eye = direction > 0 ? &right_eye : &left_eye;
    for (int step = 0; step < 12; ++step) {
        const int travel = step < 6 ? 1 : -1;
        const int height_change = step % 6 < 3 ? -5 : 5;
        left_eye.x += 2 * direction * travel;
        right_eye.x += 2 * direction * travel;
        left_eye.height += height_change;
        right_eye.height += height_change;
        growing_eye->height += travel;
        growing_eye->width += travel;
        draw_frame();
        sleep_ms(1);
        if (step == 5) {
            sleep_ms(1000);
        }
    }
    reset_eyes();
    draw_frame();
}

// Erase one lower eyelid. Its triangle has a vertical outer edge and a
// vertex five rows down on the inner side of the eye.
static void erase_eyelid(int outer, int inner, int top, int height)
{
    const int run = inner - outer;
    for (int row = 0; row <= height && top + row < DISPLAY_HEIGHT; ++row) {
        const int edge = row < 5 ? outer + run * row / 5
                                 : inner - run * (row - 5) / (height - 5);
        const int left = min_int(outer, edge);
        const int right = outer + edge - left;
        for (int x = left; x <= right; ++x) {
            display_set_pixel(x, top + row, false);
        }
    }
}

static void happy_eyes(void)
{
    reset_eyes();
    draw_frame();
    for (int offset = EYE_HEIGHT / 2; offset > 0; offset -= 2) {
        const int half_width = EYE_WIDTH / 2;
        erase_eyelid(left_eye.x - half_width - 1, left_eye.x + half_width + 1,
                     left_eye.y + offset, left_eye.height);
        erase_eyelid(right_eye.x + half_width + 1, right_eye.x - half_width - 2,
                     right_eye.y + offset, right_eye.height);
        show_frame();
        sleep_ms(1);
    }
    sleep_ms(1000);
    reset_eyes();
    draw_frame();
}

static int random_direction(void)
{
    // The Nano's unseeded Park–Miller sequence starts at 1.
    random_state = (uint32_t)((UINT64_C(16807) * random_state) % UINT32_C(2147483647));
    return (int)(random_state % 3) - 1;
}

static void saccade(int direction_x, int direction_y)
{
    for (int step = 0; step < 2; ++step) {
        const int height_change = step == 0 ? -8 : 8;
        left_eye.x += 8 * direction_x;
        right_eye.x += 8 * direction_x;
        left_eye.y += 6 * direction_y;
        right_eye.y += 6 * direction_y;
        left_eye.height += height_change;
        right_eye.height += height_change;
        draw_frame();
        sleep_ms(1);
    }
}

void eyes_demo_start(void)
{
    sleeping_eyes();
    show_frame();
    sleep_ms(3000);
}

void eyes_demo_cycle(void)
{
    wake_up();
    reset_eyes();
    draw_frame();
    move_big_eye(1);
    move_big_eye(-1);
    blink();
    sleep_ms(1000);
    blink();
    happy_eyes();
    sleeping_eyes();

    reset_eyes();
    draw_frame();
    for (int i = 0; i < 20; ++i) {
        const int x = random_direction();
        const int y = random_direction();
        saccade(x, y);
        sleep_ms(1);
        saccade(-x, -y);
        sleep_ms(1);
    }
}

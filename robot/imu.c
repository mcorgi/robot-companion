#include "imu.h"

#include <string.h>
#include "hardware/uart.h"
#include "pico/stdlib.h"
#include "config.h"

enum { FRAME_SIZE = 19 };
static uint8_t frame[FRAME_SIZE], used, previous_index;

void imu_init(void)
{
    uart_init(uart1, 115200);
    uart_set_format(uart1, 8, 1, UART_PARITY_NONE);
    gpio_set_function(IMU_UART_RX, GPIO_FUNC_UART);
    gpio_pull_up(IMU_UART_RX);
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[1] << 8 | p[0]);
}

static bool decode(attitude_t *a)
{
    uint8_t sum = 0;
    for (unsigned i = 2; i < FRAME_SIZE - 1; ++i) sum += frame[i];
    int yaw = le16(frame + 3), pitch = le16(frame + 5), roll = le16(frame + 7);
    if (sum != frame[18] || pitch < -9000 || pitch > 9000 ||
        roll < -18000 || roll > 18000 || yaw < -18000 || yaw > 18000) return false;

    uint8_t steps = (uint8_t)(frame[2] - previous_index);
    uint32_t now = time_us_32();
    if (a->valid && steps == 0) return true; // Duplicate cannot refresh the age.
    float next_pitch = pitch * (0.01f * IMU_PITCH_SIGN);
    if (a->valid && steps > 0 && steps <= 4 && now - a->received_us < 40000) {
        float rate = (next_pitch - a->pitch) * (100.0f / steps);
        a->pitch_rate += 0.5f * (rate - a->pitch_rate);
    } else {
        a->pitch_rate = 0;
    }
    a->pitch = next_pitch;
    a->roll = roll * 0.01f;
    a->yaw = yaw * 0.01f;
    a->received_us = now;
    a->valid = true;
    previous_index = frame[2];
    return true;
}

void imu_poll(attitude_t *a)
{
    // RX FIFO is drained at 200 Hz. Preserve partial reports across calls.
    for (unsigned i = 0; i < 64 && uart_is_readable(uart1); ++i) {
        uint8_t byte = uart_getc(uart1);
        if (used < 2 && byte != 0xaa) {
            used = 0;
            continue;
        }
        frame[used++] = byte;
        if (used != FRAME_SIZE) continue;
        if (decode(a)) {
            used = 0;
        } else {
            // A damaged frame may already contain the start of the next one.
            unsigned start = 1;
            while (start < used && !(frame[start] == 0xaa &&
                   (start + 1 == used || frame[start + 1] == 0xaa))) ++start;
            used -= start;
            memmove(frame, frame + start, used);
        }
    }
}

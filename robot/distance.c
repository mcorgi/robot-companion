// VL53L0X initialization adapted from Pololu's driver at revision 9f3773c.
// Copyright Pololu Corporation and STMicroelectronics. See LICENSE-vl53l0x.
#include "distance.h"

#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "config.h"

enum { ADDRESS = 0x29, IO_TIMEOUT_US = 2000 };
typedef struct { uint8_t reg, value; } setting_t;
static bool io_ok;

static void write_bytes(const uint8_t *data, size_t len)
{
    if (io_ok) io_ok = i2c_write_timeout_us(i2c1, ADDRESS, data, len, false,
                                             IO_TIMEOUT_US) == (int)len;
}

static void set(uint8_t reg, uint8_t value)
{
    uint8_t bytes[] = {reg, value};
    write_bytes(bytes, sizeof bytes);
}

static void settings(const setting_t *p, size_t len)
{
    for (size_t i = 0; i < len && io_ok; ++i) set(p[i].reg, p[i].value);
}

static void read_bytes(uint8_t reg, uint8_t *data, size_t len)
{
    if (io_ok) io_ok = i2c_write_timeout_us(i2c1, ADDRESS, &reg, 1, true,
                                             IO_TIMEOUT_US) == 1 &&
                       i2c_read_timeout_us(i2c1, ADDRESS, data, len, false,
                                            IO_TIMEOUT_US) == (int)len;
}

static uint8_t get(uint8_t reg)
{
    uint8_t value = 0;
    read_bytes(reg, &value, 1);
    return value;
}

static bool wait_bits(uint8_t reg, uint8_t mask)
{
    absolute_time_t deadline = make_timeout_time_ms(150);
    while (io_ok && !time_reached(deadline)) {
        if (get(reg) & mask) return true;
        sleep_ms(1);
    }
    return false;
}

static bool configure_spads(void)
{
    set(0x80, 1); set(0xff, 1); set(0x00, 0);
    set(0xff, 6); set(0x83, get(0x83) | 4);
    set(0xff, 7); set(0x81, 1); set(0x80, 1);
    set(0x94, 0x6b); set(0x83, 0);
    if (!wait_bits(0x83, 0xff)) return false;
    set(0x83, 1);
    uint8_t info = get(0x92);
    set(0x81, 0); set(0xff, 6); set(0x83, get(0x83) & ~4);
    set(0xff, 1); set(0x00, 1); set(0xff, 0); set(0x80, 0);

    uint8_t map[7] = {0xb0};
    read_bytes(0xb0, map + 1, 6);
    set(0xff, 1); set(0x4f, 0); set(0x4e, 0x2c);
    set(0xff, 0); set(0xb6, 0xb4);
    unsigned first = info & 0x80 ? 12 : 0;
    unsigned enabled = 0;
    for (unsigned i = 0; i < 48; ++i) {
        uint8_t *byte = &map[1 + i / 8];
        uint8_t bit = 1u << (i % 8);
        if (i < first || enabled >= (info & 0x7f)) *byte &= ~bit;
        else if (*byte & bit) ++enabled;
    }
    write_bytes(map, sizeof map);
    return io_ok;
}

static bool calibrate(uint8_t sequence, uint8_t start)
{
    set(0x01, sequence);
    set(0x00, start);
    if (!wait_bits(0x13, 7)) return false;
    set(0x0b, 1);
    set(0x00, 0);
    return io_ok;
}

bool distance_init(void)
{
    static const setting_t tuning[] = {
        {0xFF,0x01}, {0x00,0x00}, {0xFF,0x00}, {0x09,0x00}, {0x10,0x00},
        {0x11,0x00}, {0x24,0x01}, {0x25,0xFF}, {0x75,0x00}, {0xFF,0x01},
        {0x4E,0x2C}, {0x48,0x00}, {0x30,0x20}, {0xFF,0x00}, {0x30,0x09},
        {0x54,0x00}, {0x31,0x04}, {0x32,0x03}, {0x40,0x83}, {0x46,0x25},
        {0x60,0x00}, {0x27,0x00}, {0x50,0x06}, {0x51,0x00}, {0x52,0x96},
        {0x56,0x08}, {0x57,0x30}, {0x61,0x00}, {0x62,0x00}, {0x64,0x00},
        {0x65,0x00}, {0x66,0xA0}, {0xFF,0x01}, {0x22,0x32}, {0x47,0x14},
        {0x49,0xFF}, {0x4A,0x00}, {0xFF,0x00}, {0x7A,0x0A}, {0x7B,0x00},
        {0x78,0x21}, {0xFF,0x01}, {0x23,0x34}, {0x42,0x00}, {0x44,0xFF},
        {0x45,0x26}, {0x46,0x05}, {0x40,0x40}, {0x0E,0x06}, {0x20,0x1A},
        {0x43,0x40}, {0xFF,0x00}, {0x34,0x03}, {0x35,0x44}, {0xFF,0x01},
        {0x31,0x04}, {0x4B,0x09}, {0x4C,0x05}, {0x4D,0x04}, {0xFF,0x00},
        {0x44,0x00}, {0x45,0x20}, {0x47,0x08}, {0x48,0x28}, {0x67,0x00},
        {0x70,0x04}, {0x71,0x01}, {0x72,0xFE}, {0x76,0x00}, {0x77,0x00},
        {0xFF,0x01}, {0x0D,0x01}, {0xFF,0x00}, {0x80,0x01}, {0x01,0xF8},
        {0xFF,0x01}, {0x8E,0x01}, {0x00,0x01}, {0xFF,0x00}, {0x80,0x00},
    };
    i2c_init(i2c1, 400000);
    gpio_set_function(RANGE_SDA, GPIO_FUNC_I2C);
    gpio_set_function(RANGE_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(RANGE_SDA);
    gpio_pull_up(RANGE_SCL);
    io_ok = true;
    if (get(0xc0) != 0xee) return false;

    // Restart ranging from a known register page on a processor-only reboot.
    set(0xbf, 0);
    sleep_ms(2);
    set(0xbf, 1);
    sleep_ms(10);
    set(0x89, get(0x89) | 1);
    set(0x88, 0);
    set(0x80, 1); set(0xff, 1); set(0x00, 0);
    uint8_t stop_variable = get(0x91);
    set(0x00, 1); set(0xff, 0); set(0x80, 0);
    set(0x60, get(0x60) | 0x12);
    set(0x44, 0); set(0x45, 0x20);
    set(0x01, 0xff);
    if (!configure_spads()) return false;
    settings(tuning, count_of(tuning));
    set(0x0a, 4); set(0x84, get(0x84) & ~0x10); set(0x0b, 1);
    if (!calibrate(1, 0x41) || !calibrate(2, 1)) return false;
    set(0x01, 0xe8);
    set(0x80, 1); set(0xff, 1); set(0x00, 0);
    set(0x91, stop_variable);
    set(0x00, 1); set(0xff, 0); set(0x80, 0);
    set(0x00, 2); // Continuous back-to-back ranging.
    return io_ok;
}

int distance_poll(void)
{
    io_ok = true;
    if (!(get(0x13) & 7)) return io_ok ? -1 : -2;
    uint8_t data[12] = {0};
    read_bytes(0x14, data, sizeof data);
    set(0x0b, 1);
    if (!io_ok) return -2;
    if (((data[0] >> 3) & 15) != 11) return 0;
    int mm = data[10] * 256 + data[11];
    return mm <= 2000 ? mm : 0;
}

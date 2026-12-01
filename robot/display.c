#include "display.h"

#include <string.h>

#include "hardware/spi.h"
#include "pico/stdlib.h"

#include "config.h"

#define DISPLAY_PAGES (DISPLAY_HEIGHT / 8)

static uint8_t framebuffer[DISPLAY_PAGES][DISPLAY_WIDTH];

static void init_output(uint pin, bool level)
{
    gpio_init(pin);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}

static void write_spi(bool data, const uint8_t *bytes, size_t length)
{
    gpio_put(OLED_PIN_DC, data);
    gpio_put(OLED_PIN_CS, 0);
    spi_write_blocking(OLED_SPI, bytes, length);
    gpio_put(OLED_PIN_CS, 1);
}

void display_init(void)
{
    init_output(OLED_PIN_CS, true);
    init_output(OLED_PIN_DC, false);
    init_output(OLED_PIN_RESET, true);

    spi_init(OLED_SPI, OLED_SPI_HZ);
    spi_set_format(OLED_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(OLED_PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(OLED_PIN_MOSI, GPIO_FUNC_SPI);

    sleep_ms(100);
    gpio_put(OLED_PIN_RESET, 0);
    sleep_ms(100);
    gpio_put(OLED_PIN_RESET, 1);
    sleep_ms(100);

    static const uint8_t setup[] = {
        0xAE,                      // Display off while configuring.
        0xD5, 0x80,                // Display clock.
        0xA8, DISPLAY_HEIGHT - 1,  // Multiplex all 64 rows.
        0xD3, 0x00,                // Vertical offset.
        0x40,                      // Display start line.
        0xA1, 0xC8,                // Segment remap and COM scan direction.
        0xDA, 0x12,                // Alternate COM pin configuration.
        0x81, 0x80,                // Contrast.
        0xD9, 0x22,                // Precharge period.
        0xDB, 0x40,                // VCOMH setting from the Waveshare demo.
        0x20, 0x02,                // Page RAM addressing.
        0xA4, 0xA6,                // Show RAM contents with normal polarity.
    };
    write_spi(false, setup, sizeof setup);

    display_clear();
    display_show();

    static const uint8_t display_on = 0xAF;
    sleep_ms(200);
    write_spi(false, &display_on, sizeof display_on);
    sleep_ms(100);
}

void display_clear(void)
{
    memset(framebuffer, 0, sizeof framebuffer);
}

void display_set_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= DISPLAY_WIDTH || y < 0 || y >= DISPLAY_HEIGHT) {
        return;
    }

    // SSD1309 stores eight vertical pixels in each byte.
    const uint8_t mask = (uint8_t)(1u << (y % 8));
    uint8_t *pixel_byte = &framebuffer[y / 8][x];
    if (on) {
        *pixel_byte |= mask;
    } else {
        *pixel_byte &= (uint8_t)~mask;
    }
}

void display_show(void)
{
    for (unsigned page = 0; page < DISPLAY_PAGES; ++page) {
        const uint8_t address[] = {(uint8_t)(0xB0u + page), 0x00, 0x10};
        write_spi(false, address, sizeof address);
        write_spi(true, framebuffer[page], sizeof framebuffer[page]);
    }
}

#ifdef OLED_DIAGNOSTIC
void display_diagnostic_all_on(bool on)
{
    const uint8_t command = on ? 0xA5 : 0xA4;
    write_spi(false, &command, sizeof command);
}
#endif

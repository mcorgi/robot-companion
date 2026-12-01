// Standalone check for the VL53L0X distance sensor. Prints results over USB serial.

#include <stdio.h>

#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include "config.h"
#include "distance.h"

// Addresses 0x00-0x07 and 0x78-0x7F are reserved by the I2C spec.
static bool reserved_address(uint8_t address)
{
    return (address & 0x78) == 0 || (address & 0x78) == 0x78;
}

static void scan_bus(void)
{
    printf("I2C scan on GP%d (SDA) / GP%d (SCL):", DISTANCE_PIN_SDA, DISTANCE_PIN_SCL);
    int found = 0;
    for (uint8_t address = 0; address < 0x80; ++address) {
        if (reserved_address(address)) {
            continue;
        }
        uint8_t dummy;
        if (i2c_read_timeout_us(DISTANCE_I2C, address, &dummy, 1, false, 5000) >= 0) {
            printf(" 0x%02X", address);
            ++found;
        }
    }
    printf(found ? "\n" : " nothing found\n");
}

// The VL53L1X uses 16-bit register addresses; its model ID at 0x010F is 0xEACC.
static void check_for_vl53l1x(void)
{
    const uint8_t reg[] = {0x01, 0x0F};
    uint8_t id[2];
    if (i2c_write_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS, reg, 2, true, 5000) == 2 &&
        i2c_read_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS, id, 2, false, 5000) == 2 &&
        id[0] == 0xEA && id[1] == 0xCC) {
        puts("  This looks like a VL53L1X, which needs a different driver.");
    }
}

static void print_hints(distance_status_t status)
{
    switch (status) {
    case DISTANCE_ERR_NO_ACK:
        puts("  Check: VIN to 3V3(OUT), GND, SDA to GP2 (pin 4), SCL to GP3 (pin 5).");
        puts("  SDA and SCL swapped is the most common cause. XSHUT must be unconnected or high.");
        break;
    case DISTANCE_ERR_WRONG_ID:
        check_for_vl53l1x();
        break;
    default:
        puts("  The sensor answered but setup failed. Power-cycle the sensor and try again.");
        break;
    }
}

static distance_status_t bring_up(void)
{
    const distance_status_t status = distance_init();  // Also configures the I2C pins.
    scan_bus();

    uint8_t model_id, revision_id;
    if (distance_read_model_id(&model_id, &revision_id)) {
        printf("Model ID 0x%02X (expect 0xEE), revision 0x%02X\n", model_id, revision_id);
    }
    printf("Init: %s\n", distance_status_name(status));
    if (status != DISTANCE_OK) {
        print_hints(status);
    }
    return status;
}

int main(void)
{
    stdio_init_all();
    // Wait for a serial terminal so the startup report isn't lost.
    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }
    sleep_ms(200);
    puts("\nVL53L0X distance check");

    while (bring_up() != DISTANCE_OK) {
        puts("Retrying in 2 s...\n");
        sleep_ms(2000);
    }
    printf("Timing budget: %lu us\n\n", (unsigned long)distance_get_timing_budget_us());

    unsigned failures = 0;
    for (;;) {
        distance_reading_t reading;
        const absolute_time_t start = get_absolute_time();
        if (!distance_read_single(&reading)) {
            printf("Read failed (%u in a row)\n", ++failures);
            if (failures >= 5) {
                puts("Re-initializing sensor.\n");
                while (bring_up() != DISTANCE_OK) {
                    sleep_ms(2000);
                }
                failures = 0;
            }
            sleep_ms(200);
            continue;
        }
        failures = 0;
        const int64_t elapsed_us = absolute_time_diff_us(start, get_absolute_time());

        if (distance_reading_valid(&reading)) {
            printf("%5u mm  (status %2u, %lld ms)\n", reading.mm, reading.range_status, elapsed_us / 1000);
        } else {
            printf("  out of range  (raw %u, status %u)\n", reading.mm, reading.range_status);
        }
        sleep_ms(100);
    }
}

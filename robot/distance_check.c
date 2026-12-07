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
    printf("I2C scan after init on GP%d (SDA) / GP%d (SCL) at %u kHz:",
           DISTANCE_PIN_SDA, DISTANCE_PIN_SCL, DISTANCE_I2C_HZ / 1000u);
    int found = 0;
    for (uint8_t address = 0; address < 0x80; ++address) {
        if (reserved_address(address)) {
            continue;
        }
        uint8_t dummy;
        if (i2c_read_timeout_us(DISTANCE_I2C, address, &dummy, 1, false, 5000) == 1) {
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
        puts("  Measure the supply at the breakout and check common ground. Check XSHUT is not held low.");
        printf("  Trace SDA to GP%d and SCL to GP%d. Check both idle high at Pico logic level.\n",
               DISTANCE_PIN_SDA, DISTANCE_PIN_SCL);
        break;
    case DISTANCE_ERR_WRONG_ID:
        check_for_vl53l1x();
        break;
    case DISTANCE_ERR_VHV_TIMEOUT:
    case DISTANCE_ERR_PHASE_TIMEOUT:
        puts("  No ready flag within 500 ms. Check the supply at the sensor during calibration.");
        break;
    case DISTANCE_ERR_VHV_I2C:
    case DISTANCE_ERR_PHASE_I2C:
    case DISTANCE_ERR_I2C:
        puts("  A register transfer failed. Check sensor power, ground, SDA/SCL connections and pull-ups.");
        break;
    default:
        break;
    }
}

static void check_calibration_registers(distance_status_t status)
{
    const bool vhv = status == DISTANCE_ERR_VHV_TIMEOUT || status == DISTANCE_ERR_VHV_I2C;
    const bool phase = status == DISTANCE_ERR_PHASE_TIMEOUT || status == DISTANCE_ERR_PHASE_I2C;
    if (!vhv && !phase) return;

    // A later model-ID read alone cannot show whether the sensor kept its setup.
    sleep_ms(25);
    const uint8_t regs[] = {0x01, 0x13};  // Sequence selection and interrupt status.
    uint8_t values[2];
    for (unsigned i = 0; i < 2; ++i) {
        if (i2c_write_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS, &regs[i], 1, true, 10000) != 1 ||
            i2c_read_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS, &values[i], 1, false, 10000) != 1) {
            printf("After failure: register 0x%02X still unreadable\n", regs[i]);
            return;
        }
    }
    printf("After failure: sequence=0x%02X (requested 0x%02X), status=0x%02X\n",
           values[0], vhv ? 0x01 : 0x02, values[1]);
}

static distance_status_t bring_up(void)
{
    const distance_status_t status = distance_init();  // Also configures the I2C pins.
    printf("Init: %s\n", distance_status_name(status));
    check_calibration_registers(status);
    scan_bus();

    uint8_t model_id, revision_id;
    if (distance_read_model_id(&model_id, &revision_id)) {
        printf("Model ID 0x%02X (expect 0xEE), revision 0x%02X\n", model_id, revision_id);
    }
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

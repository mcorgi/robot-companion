// MPU6050 driver. Registers: InvenSense RM-MPU-6000A-00 rev 4.0.

#include "imu.h"

#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include "config.h"

#define TIMEOUT_US 5000u

static volatile bool ready;
static volatile uint32_t ready_us;

static bool write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    return i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDRESS, data, 2, false, TIMEOUT_US) == 2;
}

// Interrupt: just note the time. The I2C read happens in the main loop.
static void on_data_ready(uint gpio, uint32_t events)
{
    (void)gpio;
    (void)events;
    ready_us = time_us_32();
    ready = true;
}

bool imu_init(void)
{
    i2c_init(IMU_I2C, IMU_I2C_HZ);
    gpio_set_function(IMU_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(IMU_PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_PIN_SDA);
    gpio_pull_up(IMU_PIN_SCL);

    if (!write_reg(0x6B, 0x80)) return false;  // PWR_MGMT_1: reset.
    sleep_ms(100);
    const bool ok = write_reg(0x6B, 0x01) &&   // PWR_MGMT_1: wake, gyro X clock.
                    write_reg(0x1A, 0x03) &&   // CONFIG: 44 Hz low-pass, 1 kHz rate.
                    write_reg(0x19, 4) &&      // SMPLRT_DIV: 1 kHz / 5 = 200 Hz.
                    write_reg(0x1B, 2 << 3) && // GYRO_CONFIG: +/-1000 deg/s.
                    write_reg(0x1C, 1 << 3) && // ACCEL_CONFIG: +/-4 g.
                    write_reg(0x37, 0x00) &&   // INT_PIN_CFG: active high 50 us pulse.
                    write_reg(0x38, 0x01);     // INT_ENABLE: data ready.
    if (!ok) return false;

    gpio_init(IMU_PIN_INT);
    gpio_pull_down(IMU_PIN_INT);
    gpio_set_irq_enabled_with_callback(IMU_PIN_INT, GPIO_IRQ_EDGE_RISE, true, on_data_ready);
    ready = false;
    return true;
}

bool imu_data_ready(void)
{
    const bool was_ready = ready;
    ready = false;
    return was_ready;
}

bool imu_read(imu_sample_t *s)
{
    // Burst read of ACCEL_XOUT_H..GYRO_ZOUT_L (big-endian), all from one sample.
    uint8_t reg = 0x3B, raw[14];
    if (i2c_write_timeout_us(IMU_I2C, IMU_I2C_ADDRESS, &reg, 1, true, TIMEOUT_US) != 1 ||
        i2c_read_timeout_us(IMU_I2C, IMU_I2C_ADDRESS, raw, 14, false, TIMEOUT_US) != 14) {
        return false;
    }
    // Flip axes to the reference mounting, so everything downstream is the same.
    static const float sign[3] = IMU_AXIS_SIGN;
    for (int i = 0; i < 3; ++i) {
        s->accel_g[i] = sign[i] * (int16_t)(raw[2 * i] << 8 | raw[2 * i + 1]) / 8192.0f;
        s->gyro_dps[i] = sign[i] * (int16_t)(raw[8 + 2 * i] << 8 | raw[9 + 2 * i]) / 32.8f;
    }
    s->time_us = ready_us;
    return true;
}

// VL53L0X driver. ST doesn't document the sensor's registers, so the setup
// sequence follows ST's VL53L0X API as distilled by Pololu's vl53l0x-arduino
// library (https://github.com/pololu/vl53l0x-arduino).

#include "distance.h"

#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include "config.h"
#if DISTANCE_TRACE_I2C
#include <stdio.h>
#endif

enum {
    REG_SYSRANGE_START = 0x00,
    REG_SYSTEM_SEQUENCE_CONFIG = 0x01,
    REG_SYSTEM_INTERMEASUREMENT_PERIOD = 0x04,
    REG_SYSTEM_INTERRUPT_CONFIG_GPIO = 0x0A,
    REG_SYSTEM_INTERRUPT_CLEAR = 0x0B,
    REG_RESULT_INTERRUPT_STATUS = 0x13,
    REG_RESULT_RANGE_STATUS = 0x14,
    REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44,
    REG_MSRC_CONFIG_TIMEOUT_MACROP = 0x46,
    REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD = 0x4E,
    REG_DYNAMIC_SPAD_REF_EN_START_OFFSET = 0x4F,
    REG_PRE_RANGE_CONFIG_VCSEL_PERIOD = 0x50,
    REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x51,
    REG_MSRC_CONFIG_CONTROL = 0x60,
    REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD = 0x70,
    REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x71,
    REG_GPIO_HV_MUX_ACTIVE_HIGH = 0x84,
    REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV = 0x89,
    REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 = 0xB0,
    REG_GLOBAL_CONFIG_REF_EN_START_SELECT = 0xB6,
    REG_IDENTIFICATION_MODEL_ID = 0xC0,
    REG_IDENTIFICATION_REVISION_ID = 0xC2,
    REG_OSC_CALIBRATE_VAL = 0xF8,
};

#define MODEL_ID 0xEE
#define I2C_TIMEOUT_US 10000u
#define POLL_TIMEOUT_US 500000u

typedef struct {
    bool tcc, msrc, dss, pre_range, final_range;
} sequence_enables_t;

typedef struct {
    uint16_t pre_range_vcsel_period_pclks, final_range_vcsel_period_pclks;
    uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
} sequence_timeouts_t;

static uint8_t stop_variable;
static uint32_t timing_budget_us;
static bool io_error;

// ---- Register access --------------------------------------------------------

static bool transfer_ok(uint8_t reg, const char *operation, int actual, size_t expected)
{
    if (actual == (int)expected) return true;
#if DISTANCE_TRACE_I2C
    if (!io_error) {
        const char *reason = actual == PICO_ERROR_TIMEOUT ? "timeout" :
                             actual == PICO_ERROR_GENERIC ? "bus abort/NACK" : "short transfer";
        printf("I2C failure: %s reg=0x%02X result=%d (%s), expected=%u bytes\n",
               operation, reg, actual, reason, (unsigned)expected);
    }
#else
    (void)reg;
    (void)operation;
#endif
    io_error = true;
    return false;
}

static void write_bytes(uint8_t reg, const uint8_t *data, size_t length)
{
    uint8_t buffer[7];
    buffer[0] = reg;
    for (size_t i = 0; i < length; ++i) {
        buffer[i + 1] = data[i];
    }
    const int written = i2c_write_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS, buffer,
                                             length + 1, false, I2C_TIMEOUT_US);
    transfer_ok(reg, "write", written, length + 1);
}

static void read_bytes(uint8_t reg, uint8_t *data, size_t length)
{
    const int selected = i2c_write_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS,
                                               &reg, 1, true, I2C_TIMEOUT_US);
    if (!transfer_ok(reg, "select register for read", selected, 1) ||
        !transfer_ok(reg, "read data", i2c_read_timeout_us(DISTANCE_I2C, DISTANCE_I2C_ADDRESS,
                                                           data, length, false, I2C_TIMEOUT_US), length)) {
        for (size_t i = 0; i < length; ++i) {
            data[i] = 0;
        }
    }
}

static void write_reg(uint8_t reg, uint8_t value)
{
    write_bytes(reg, &value, 1);
}

static void write_reg16(uint8_t reg, uint16_t value)
{
    const uint8_t data[] = {(uint8_t)(value >> 8), (uint8_t)value};
    write_bytes(reg, data, sizeof data);
}

static void write_reg32(uint8_t reg, uint32_t value)
{
    const uint8_t data[] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8),
                            (uint8_t)value};
    write_bytes(reg, data, sizeof data);
}

static uint8_t read_reg(uint8_t reg)
{
    uint8_t value;
    read_bytes(reg, &value, 1);
    return value;
}

static uint16_t read_reg16(uint8_t reg)
{
    uint8_t data[2];
    read_bytes(reg, data, sizeof data);
    return (uint16_t)((data[0] << 8) | data[1]);
}

// Each register/value pair is written in order.
static void write_sequence(const uint8_t (*pairs)[2], size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        write_reg(pairs[i][0], pairs[i][1]);
    }
}

// Waits until (read_reg(reg) & mask) != 0 when want_set, or == 0 otherwise.
static bool wait_for(uint8_t reg, uint8_t mask, bool want_set)
{
    const absolute_time_t deadline = make_timeout_time_us(POLL_TIMEOUT_US);
    for (;;) {
        const bool is_set = (read_reg(reg) & mask) != 0;
        if (io_error) {
            return false;
        }
        if (is_set == want_set) {
            return true;
        }
        if (time_reached(deadline)) {
            return false;
        }
    }
}

// ---- Timing budget helpers ----------------------------------------------------

static uint16_t decode_vcsel_period(uint8_t value)
{
    return (uint16_t)((value + 1u) << 1);
}

static uint32_t macro_period_ns(uint16_t vcsel_period_pclks)
{
    return ((2304u * vcsel_period_pclks * 1655u) + 500u) / 1000u;
}

static uint32_t mclks_to_us(uint16_t mclks, uint16_t vcsel_period_pclks)
{
    const uint32_t period_ns = macro_period_ns(vcsel_period_pclks);
    return ((mclks * period_ns) + 500u) / 1000u;
}

static uint32_t us_to_mclks(uint32_t us, uint16_t vcsel_period_pclks)
{
    const uint32_t period_ns = macro_period_ns(vcsel_period_pclks);
    return ((us * 1000u) + (period_ns / 2u)) / period_ns;
}

static uint16_t decode_timeout(uint16_t value)
{
    return (uint16_t)(((value & 0x00FFu) << ((value & 0xFF00u) >> 8)) + 1u);
}

static uint16_t encode_timeout(uint32_t mclks)
{
    if (mclks == 0) {
        return 0;
    }
    uint32_t ls_byte = mclks - 1u;
    uint16_t ms_byte = 0;
    while ((ls_byte & 0xFFFFFF00u) != 0) {
        ls_byte >>= 1;
        ++ms_byte;
    }
    return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFFu));
}

static sequence_enables_t get_sequence_enables(void)
{
    const uint8_t config = read_reg(REG_SYSTEM_SEQUENCE_CONFIG);
    return (sequence_enables_t){
        .tcc = (config >> 4) & 1u,
        .dss = (config >> 3) & 1u,
        .msrc = (config >> 2) & 1u,
        .pre_range = (config >> 6) & 1u,
        .final_range = (config >> 7) & 1u,
    };
}

static sequence_timeouts_t get_sequence_timeouts(const sequence_enables_t *enables)
{
    sequence_timeouts_t t;
    t.pre_range_vcsel_period_pclks = decode_vcsel_period(read_reg(REG_PRE_RANGE_CONFIG_VCSEL_PERIOD));
    t.msrc_dss_tcc_mclks = (uint16_t)(read_reg(REG_MSRC_CONFIG_TIMEOUT_MACROP) + 1u);
    t.msrc_dss_tcc_us = mclks_to_us(t.msrc_dss_tcc_mclks, t.pre_range_vcsel_period_pclks);
    t.pre_range_mclks = decode_timeout(read_reg16(REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    t.pre_range_us = mclks_to_us(t.pre_range_mclks, t.pre_range_vcsel_period_pclks);
    t.final_range_vcsel_period_pclks = decode_vcsel_period(read_reg(REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD));
    t.final_range_mclks = decode_timeout(read_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    if (enables->pre_range) {
        t.final_range_mclks = (uint16_t)(t.final_range_mclks - t.pre_range_mclks);
    }
    t.final_range_us = mclks_to_us(t.final_range_mclks, t.final_range_vcsel_period_pclks);
    return t;
}

enum {
    START_OVERHEAD_GET = 1910,
    START_OVERHEAD_SET = 1320,
    END_OVERHEAD = 960,
    MSRC_OVERHEAD = 660,
    TCC_OVERHEAD = 590,
    DSS_OVERHEAD = 690,
    PRE_RANGE_OVERHEAD = 660,
    FINAL_RANGE_OVERHEAD = 550,
    MIN_TIMING_BUDGET = 20000,
};

// Time used by every enabled step except the final range.
static uint32_t budget_before_final(const sequence_enables_t *e, const sequence_timeouts_t *t,
                                    uint32_t start_overhead)
{
    uint32_t us = start_overhead + END_OVERHEAD;
    if (e->tcc) {
        us += t->msrc_dss_tcc_us + TCC_OVERHEAD;
    }
    if (e->dss) {
        us += 2u * (t->msrc_dss_tcc_us + DSS_OVERHEAD);
    } else if (e->msrc) {
        us += t->msrc_dss_tcc_us + MSRC_OVERHEAD;
    }
    if (e->pre_range) {
        us += t->pre_range_us + PRE_RANGE_OVERHEAD;
    }
    return us;
}

static uint32_t read_timing_budget_us(void)
{
    const sequence_enables_t e = get_sequence_enables();
    const sequence_timeouts_t t = get_sequence_timeouts(&e);
    uint32_t us = budget_before_final(&e, &t, START_OVERHEAD_GET);
    if (e.final_range) {
        us += t.final_range_us + FINAL_RANGE_OVERHEAD;
    }
    return us;
}

bool distance_set_timing_budget_us(uint32_t budget_us)
{
    if (budget_us < MIN_TIMING_BUDGET) {
        return false;
    }
    io_error = false;
    const sequence_enables_t e = get_sequence_enables();
    const sequence_timeouts_t t = get_sequence_timeouts(&e);
    if (!e.final_range) {
        return !io_error;
    }

    const uint32_t used_us = budget_before_final(&e, &t, START_OVERHEAD_SET) + FINAL_RANGE_OVERHEAD;
    if (used_us > budget_us) {
        return false;
    }
    uint32_t final_mclks = us_to_mclks(budget_us - used_us, t.final_range_vcsel_period_pclks);
    if (e.pre_range) {
        final_mclks += t.pre_range_mclks;
    }
    write_reg16(REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_mclks));
    if (io_error) {
        return false;
    }
    timing_budget_us = budget_us;
    return true;
}

uint32_t distance_get_timing_budget_us(void)
{
    return timing_budget_us;
}

// ---- Initialization -----------------------------------------------------------

static bool get_spad_info(uint8_t *count, bool *type_is_aperture)
{
    static const uint8_t enter[][2] = {{0x80, 0x01}, {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x06}};
    write_sequence(enter, sizeof enter / sizeof enter[0]);
    write_reg(0x83, read_reg(0x83) | 0x04);
    static const uint8_t request[][2] = {{0xFF, 0x07}, {0x81, 0x01}, {0x80, 0x01}, {0x94, 0x6B}, {0x83, 0x00}};
    write_sequence(request, sizeof request / sizeof request[0]);

    if (!wait_for(0x83, 0xFF, true)) {
        return false;
    }
    write_reg(0x83, 0x01);
    const uint8_t info = read_reg(0x92);
    *count = info & 0x7Fu;
    *type_is_aperture = (info >> 7) & 1u;

    write_reg(0x81, 0x00);
    write_reg(0xFF, 0x06);
    write_reg(0x83, read_reg(0x83) & (uint8_t)~0x04u);
    static const uint8_t leave[][2] = {{0xFF, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00}};
    write_sequence(leave, sizeof leave / sizeof leave[0]);
    return !io_error;
}

static bool single_ref_calibration(uint8_t vhv_init_byte)
{
    if (io_error) return false;  // The sequence selection must have succeeded.
    write_reg(REG_SYSRANGE_START, 0x01u | vhv_init_byte);
    if (io_error) return false;

    // Poll only the read-only ready bits. Never replay a calibration command.
    const absolute_time_t deadline = make_timeout_time_us(POLL_TIMEOUT_US);
    unsigned consecutive_errors = 0;
    for (;;) {
        sleep_ms(2);
        io_error = false;
        const uint8_t status = read_reg(REG_RESULT_INTERRUPT_STATUS);
        if (io_error) {
            if (++consecutive_errors == 3) return false;
        } else {
            consecutive_errors = 0;
            if (status & 0x07u) break;
        }
        if (time_reached(deadline)) return false;
    }
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    write_reg(REG_SYSRANGE_START, 0x00);
    return !io_error;
}

// Default tuning settings from ST's API (vl53l0x_tuning.h).
static const uint8_t tuning_settings[][2] = {
    {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
    {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
    {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
    {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
    {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
    {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
    {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21}, {0xFF, 0x01},
    {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
    {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
    {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
    {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04},
    {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
    {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
    {0xFF, 0x00}, {0x80, 0x00},
};

static void init_i2c(void)
{
    i2c_init(DISTANCE_I2C, DISTANCE_I2C_HZ);
    gpio_set_function(DISTANCE_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(DISTANCE_PIN_SCL, GPIO_FUNC_I2C);
    // Most breakouts have their own pull-ups; these are a weak backup.
    gpio_pull_up(DISTANCE_PIN_SDA);
    gpio_pull_up(DISTANCE_PIN_SCL);
}

bool distance_read_model_id(uint8_t *model_id, uint8_t *revision_id)
{
    io_error = false;
    *model_id = read_reg(REG_IDENTIFICATION_MODEL_ID);
    *revision_id = read_reg(REG_IDENTIFICATION_REVISION_ID);
    return !io_error;
}

distance_status_t distance_init(void)
{
    init_i2c();
    sleep_ms(2);  // Sensor boot time after power-up is 1.2 ms.

    uint8_t model_id, revision_id;
    if (!distance_read_model_id(&model_id, &revision_id)) {
        return DISTANCE_ERR_NO_ACK;
    }
    if (model_id != MODEL_ID) {
        return DISTANCE_ERR_WRONG_ID;
    }

    // Run the sensor's I/O at 2.8 V levels, as breakout boards expect.
    write_reg(REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, read_reg(REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV) | 0x01);

    // Set I2C standard mode.
    write_reg(0x88, 0x00);
    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    stop_variable = read_reg(0x91);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);

    // Disable the MSRC and pre-range signal rate limit checks.
    write_reg(REG_MSRC_CONFIG_CONTROL, read_reg(REG_MSRC_CONFIG_CONTROL) | 0x12);
    // Return signal rate limit of 0.25 MCPS, in 9.7 fixed point.
    write_reg16(REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(0.25f * (1 << 7)));
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xFF);
    if (io_error) {
        return DISTANCE_ERR_I2C;
    }

    // Reference SPAD setup.
    uint8_t spad_count;
    bool spad_type_is_aperture;
    if (!get_spad_info(&spad_count, &spad_type_is_aperture)) {
        return io_error ? DISTANCE_ERR_I2C : DISTANCE_ERR_SPAD_INFO;
    }

    uint8_t spad_map[6];
    read_bytes(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, spad_map, sizeof spad_map);
    write_reg(0xFF, 0x01);
    write_reg(REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    write_reg(REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    write_reg(0xFF, 0x00);
    write_reg(REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    const uint8_t first_spad = spad_type_is_aperture ? 12 : 0;
    uint8_t spads_enabled = 0;
    for (uint8_t i = 0; i < 48; ++i) {
        const uint8_t bit = (uint8_t)(1u << (i % 8));
        if (i < first_spad || spads_enabled == spad_count) {
            spad_map[i / 8] &= (uint8_t)~bit;
        } else if (spad_map[i / 8] & bit) {
            ++spads_enabled;
        }
    }
    write_bytes(REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, spad_map, sizeof spad_map);

    write_sequence(tuning_settings, sizeof tuning_settings / sizeof tuning_settings[0]);

    // Signal "new sample ready" on GPIO1, active low.
    write_reg(REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    write_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH, read_reg(REG_GPIO_HV_MUX_ACTIVE_HIGH) & (uint8_t)~0x10u);
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    // Disable the MSRC and TCC steps, then give their time to the final range.
    timing_budget_us = read_timing_budget_us();
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);
    if (io_error || !distance_set_timing_budget_us(timing_budget_us)) {
        return DISTANCE_ERR_I2C;
    }

    // VHV and phase calibration.
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!single_ref_calibration(0x40)) {
        return io_error ? DISTANCE_ERR_VHV_I2C : DISTANCE_ERR_VHV_TIMEOUT;
    }
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!single_ref_calibration(0x00)) {
        return io_error ? DISTANCE_ERR_PHASE_I2C : DISTANCE_ERR_PHASE_TIMEOUT;
    }
    write_reg(REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    return io_error ? DISTANCE_ERR_I2C : DISTANCE_OK;
}

const char *distance_status_name(distance_status_t status)
{
    switch (status) {
    case DISTANCE_OK:
        return "ok";
    case DISTANCE_ERR_NO_ACK:
        return "no response at I2C address";
    case DISTANCE_ERR_WRONG_ID:
        return "unexpected model ID (not a VL53L0X)";
    case DISTANCE_ERR_SPAD_INFO:
        return "timed out reading SPAD info";
    case DISTANCE_ERR_VHV_TIMEOUT:
        return "VHV calibration timed out waiting for ready";
    case DISTANCE_ERR_PHASE_TIMEOUT:
        return "phase calibration timed out waiting for ready";
    case DISTANCE_ERR_VHV_I2C:
        return "I2C transfer failed during VHV calibration";
    case DISTANCE_ERR_PHASE_I2C:
        return "I2C transfer failed during phase calibration";
    case DISTANCE_ERR_I2C:
        return "I2C error during setup";
    }
    return "unknown";
}

// ---- Ranging --------------------------------------------------------------------

static void restore_stop_variable(void)
{
    write_reg(0x80, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    write_reg(0x91, stop_variable);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
    write_reg(0x80, 0x00);
}

static void read_result(distance_reading_t *reading)
{
    uint8_t result[12];
    read_bytes(REG_RESULT_RANGE_STATUS, result, sizeof result);
    reading->range_status = (result[0] >> 3) & 0x0Fu;
    reading->mm = (uint16_t)((result[10] << 8) | result[11]);
    write_reg(REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

bool distance_read_single(distance_reading_t *reading)
{
    io_error = false;
    restore_stop_variable();
    write_reg(REG_SYSRANGE_START, 0x01);
    // The start bit clears once the measurement begins.
    if (!wait_for(REG_SYSRANGE_START, 0x01, false)) {
        return false;
    }
    if (!wait_for(REG_RESULT_INTERRUPT_STATUS, 0x07, true)) {
        return false;
    }
    read_result(reading);
    return !io_error;
}

bool distance_start_continuous(uint32_t period_ms)
{
    io_error = false;
    restore_stop_variable();
    if (period_ms != 0) {
        const uint16_t osc_calibrate = read_reg16(REG_OSC_CALIBRATE_VAL);
        if (osc_calibrate != 0) {
            period_ms *= osc_calibrate;
        }
        write_reg32(REG_SYSTEM_INTERMEASUREMENT_PERIOD, period_ms);
        write_reg(REG_SYSRANGE_START, 0x04);  // Timed mode.
    } else {
        write_reg(REG_SYSRANGE_START, 0x02);  // Back-to-back mode.
    }
    return !io_error;
}

void distance_stop_continuous(void)
{
    write_reg(REG_SYSRANGE_START, 0x01);
    write_reg(0xFF, 0x01);
    write_reg(0x00, 0x00);
    write_reg(0x91, 0x00);
    write_reg(0x00, 0x01);
    write_reg(0xFF, 0x00);
}

bool distance_poll(distance_reading_t *reading)
{
    io_error = false;
    if ((read_reg(REG_RESULT_INTERRUPT_STATUS) & 0x07) == 0 || io_error) {
        return false;
    }
    read_result(reading);
    return !io_error;
}

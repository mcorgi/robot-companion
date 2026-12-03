// BNO085 driver over SPI. The sensor speaks CEVA's SH-2 protocol wrapped in
// SHTP packets; this covers what the robot needs: reset, product ID, enabling
// reports, and decoding the motion and orientation reports.
// References: CEVA "SH-2 Reference Manual", "SHTP Reference Manual" and the
// BNO08X datasheet (SPI section).
//
// SPI rules for the BNO08x: mode 3, at most 3 MHz. The host may only start a
// transaction while INT is low. Each transaction is full duplex: the sensor
// sends its next packet while the host sends its own (or zeros), and the host
// clocks as many bytes as the longer of the two. To send when the sensor has
// nothing waiting, the host pulls WAKE low and waits for INT.

#include "imu.h"

#include <math.h>
#include <string.h>

#include "hardware/spi.h"
#include "pico/stdlib.h"

#include "config.h"

#if IMU_PIN_INT < 0 || IMU_PIN_RST < 0 || IMU_PIN_WAKE < 0
#error "The BNO085 needs INT, RST and WAKE wired in SPI mode (see docs/wiring.md)."
#endif

// SHTP channels.
enum {
    CHANNEL_COMMAND = 0,
    CHANNEL_EXECUTABLE = 1,
    CHANNEL_CONTROL = 2,
    CHANNEL_REPORTS = 3,
    CHANNEL_WAKE_REPORTS = 4,
    CHANNEL_GYRO_ROTATION = 5,
    CHANNEL_COUNT = 6,
};

enum {
    ID_TIMESTAMP_REBASE = 0xFA,
    ID_BASE_TIMESTAMP = 0xFB,
    ID_SET_FEATURE = 0xFD,
    ID_PRODUCT_ID_REQUEST = 0xF9,
    ID_PRODUCT_ID_RESPONSE = 0xF8,
    EXECUTABLE_RESET = 0x01,           // Host -> sensor on the executable channel.
    EXECUTABLE_RESET_COMPLETE = 0x01,  // Sensor -> host on the executable channel.
};

#define HEADER_LEN 4
#define MAX_TX_LEN (HEADER_LEN + 24)
#define PRODUCT_ID_RECORD_LEN 16
#define MAX_PRODUCT_IDS 4
#define RX_BUFFER_LEN 1024
#define WAKE_TIMEOUT_US 50000u
#define STARTUP_TIMEOUT_MS 1500u

static uint8_t rx_buffer[RX_BUFFER_LEN];
static uint8_t tx_sequence[CHANNEL_COUNT];
static imu_product_id_t product_ids[MAX_PRODUCT_IDS];
static size_t product_id_count;
static bool reset_complete;   // The sensor reported finishing a reset.
static bool initialized;      // imu_init succeeded; later resets are unexpected.
static bool unexpected_reset;
static bool got_sensor_report;
static imu_data_t scratch;    // Holds reports that arrive during imu_init or a write.

// ---- Pins ----------------------------------------------------------------------

static void init_output(uint pin, bool level)
{
    gpio_init(pin);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}

static void init_pins(void)
{
    spi_init(IMU_SPI, IMU_SPI_HZ);
    // Mode 3: clock idles high, data sampled on the rising edge.
    spi_set_format(IMU_SPI, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    gpio_set_function(IMU_PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(IMU_PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(IMU_PIN_MISO, GPIO_FUNC_SPI);
    init_output(IMU_PIN_CS, 1);
    // WAKE is also the PS0 strap: it must be high when RST is released to select SPI.
    init_output(IMU_PIN_WAKE, 1);
    init_output(IMU_PIN_RST, 1);
    gpio_init(IMU_PIN_INT);
    gpio_set_dir(IMU_PIN_INT, GPIO_IN);
    gpio_pull_up(IMU_PIN_INT);
}

static bool int_asserted(void)
{
    return !gpio_get(IMU_PIN_INT);
}

static bool wait_for_int(uint32_t timeout_us)
{
    const absolute_time_t deadline = make_timeout_time_us(timeout_us);
    while (!int_asserted()) {
        if (time_reached(deadline)) {
            return false;
        }
    }
    return true;
}

static int16_t read_i16(const uint8_t *p)
{
    return (int16_t)(p[0] | (p[1] << 8));
}

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ---- Report decoding -----------------------------------------------------------

// Length of each report that can appear on the report channels, so unknown
// fields can be skipped. Zero means unknown: stop parsing that packet.
static size_t report_length(uint8_t id)
{
    switch (id) {
    case ID_TIMESTAMP_REBASE:
    case ID_BASE_TIMESTAMP:
        return 5;
    case IMU_REPORT_ACCELEROMETER:
    case IMU_REPORT_GYROSCOPE:
    case IMU_REPORT_MAGNETOMETER:
    case IMU_REPORT_LINEAR_ACCELERATION:
    case IMU_REPORT_GRAVITY:
        return 10;
    case IMU_REPORT_GAME_ROTATION_VECTOR:
        return 12;
    case IMU_REPORT_ROTATION_VECTOR:
    case 0x09:  // Geomagnetic rotation vector
        return 14;
    case 0x07:  // Uncalibrated gyroscope
    case 0x0F:  // Uncalibrated magnetometer
    case 0x14:  // Raw accelerometer
    case 0x15:  // Raw gyroscope
    case 0x16:  // Raw magnetometer
        return 16;
    default:
        return 0;
    }
}

// Values are fixed point; q is the number of fractional bits.
static imu_vec3_t decode_vec3(const uint8_t *p, int q)
{
    const float scale = 1.0f / (float)(1 << q);
    return (imu_vec3_t){read_i16(p) * scale, read_i16(p + 2) * scale, read_i16(p + 4) * scale};
}

static imu_quat_t decode_quat(const uint8_t *p)
{
    const float scale = 1.0f / (float)(1 << 14);
    return (imu_quat_t){read_i16(p) * scale, read_i16(p + 2) * scale, read_i16(p + 4) * scale,
                        read_i16(p + 6) * scale};
}

// Every sensor report: ID, sequence number, status, delay, then the values.
static void handle_sensor_report(imu_data_t *data, const uint8_t *report)
{
    const uint8_t id = report[0];
    const uint8_t *values = report + 4;
    switch (id) {
    case IMU_REPORT_ACCELEROMETER:
        data->accel = decode_vec3(values, 8);
        break;
    case IMU_REPORT_GYROSCOPE:
        data->gyro = decode_vec3(values, 9);
        break;
    case IMU_REPORT_MAGNETOMETER:
        data->mag = decode_vec3(values, 4);
        break;
    case IMU_REPORT_LINEAR_ACCELERATION:
        data->linear_accel = decode_vec3(values, 8);
        break;
    case IMU_REPORT_GRAVITY:
        data->gravity = decode_vec3(values, 8);
        break;
    case IMU_REPORT_ROTATION_VECTOR:
        data->rotation = decode_quat(values);
        data->rotation_accuracy_rad = read_i16(values + 8) / (float)(1 << 12);
        break;
    case IMU_REPORT_GAME_ROTATION_VECTOR:
        data->game_rotation = decode_quat(values);
        break;
    default:
        return;  // Timestamps and reports this driver doesn't decode.
    }
    data->accuracy[id] = report[2] & 0x03u;
    data->updated |= 1u << id;
    got_sensor_report = true;
}

static void handle_reports(imu_data_t *data, const uint8_t *payload, size_t length)
{
    size_t offset = 0;
    while (offset < length) {
        const size_t report_len = report_length(payload[offset]);
        if (report_len == 0 || offset + report_len > length) {
            break;
        }
        handle_sensor_report(data, payload + offset);
        offset += report_len;
    }
}

static void handle_control(const uint8_t *payload, size_t length)
{
    for (size_t offset = 0; offset + PRODUCT_ID_RECORD_LEN <= length; offset += PRODUCT_ID_RECORD_LEN) {
        const uint8_t *record = payload + offset;
        if (record[0] != ID_PRODUCT_ID_RESPONSE) {
            break;
        }
        if (product_id_count < MAX_PRODUCT_IDS) {
            product_ids[product_id_count++] = (imu_product_id_t){
                .reset_cause = record[1],
                .version_major = record[2],
                .version_minor = record[3],
                .part_number = read_u32(record + 4),
                .build = read_u32(record + 8),
                .version_patch = (uint16_t)(record[12] | (record[13] << 8)),
            };
        }
    }
}

// Handles one received packet (header included).
static void handle_packet(imu_data_t *data, const uint8_t *packet, size_t length)
{
    if (packet[1] & 0x80u) {
        return;  // Tail of a packet longer than the buffer (only the startup advertisement).
    }
    const uint8_t *payload = packet + HEADER_LEN;
    const size_t payload_len = length - HEADER_LEN;
    switch (packet[2]) {
    case CHANNEL_EXECUTABLE:
        if (payload[0] == EXECUTABLE_RESET_COMPLETE) {
            reset_complete = true;
            if (initialized) {
                unexpected_reset = true;
            }
        }
        break;
    case CHANNEL_CONTROL:
        handle_control(payload, payload_len);
        break;
    case CHANNEL_REPORTS:
    case CHANNEL_WAKE_REPORTS:
        handle_reports(data, payload, payload_len);
        break;
    default:
        break;  // Advertisement and other channels aren't needed.
    }
}

// One full-duplex transaction; call only while INT is low. Sends tx (or zeros)
// and handles whatever packet the sensor sends back. Returns -1 if the header
// is garbage (MISO stuck high), 0 if the sensor had nothing to send, 1 otherwise.
static int transfer(imu_data_t *data, const uint8_t *tx, size_t tx_len)
{
    static const uint8_t no_tx[HEADER_LEN] = {0};
    gpio_put(IMU_PIN_CS, 0);
    spi_write_read_blocking(IMU_SPI, tx ? tx : no_tx, rx_buffer, HEADER_LEN);
    const uint16_t raw_len = (uint16_t)(rx_buffer[0] | (rx_buffer[1] << 8));
    const uint16_t rx_len = raw_len == 0xFFFFu ? 0 : (raw_len & 0x7FFFu);
    const size_t rx_take = rx_len < RX_BUFFER_LEN ? rx_len : RX_BUFFER_LEN;

    // Finish sending our packet, then keep clocking until theirs is in.
    size_t done = HEADER_LEN;
    if (tx_len > done) {
        spi_write_read_blocking(IMU_SPI, tx + done, rx_buffer + done, tx_len - done);
        done = tx_len;
    }
    if (rx_take > done) {
        spi_read_blocking(IMU_SPI, 0, rx_buffer + done, rx_take - done);
    }
    gpio_put(IMU_PIN_CS, 1);

    if (raw_len == 0xFFFFu) {
        return -1;
    }
    if (rx_take <= HEADER_LEN) {
        return 0;
    }
    handle_packet(data, rx_buffer, rx_take);
    return 1;
}

static bool write_packet(uint8_t channel, const uint8_t *payload, size_t length)
{
    uint8_t buffer[MAX_TX_LEN];
    const size_t total = HEADER_LEN + length;
    if (total > sizeof buffer) {
        return false;
    }
    buffer[0] = (uint8_t)total;
    buffer[1] = (uint8_t)(total >> 8);
    buffer[2] = channel;
    buffer[3] = tx_sequence[channel]++;
    memcpy(buffer + HEADER_LEN, payload, length);

    // WAKE asks the sensor to open a transaction by pulling INT low.
    gpio_put(IMU_PIN_WAKE, 0);
    const bool ready = wait_for_int(WAKE_TIMEOUT_US);
    gpio_put(IMU_PIN_WAKE, 1);
    return ready && transfer(&scratch, buffer, total) >= 0;
}

// Reads and handles one packet if INT says one is waiting. Returns -1 on a bus
// error, 0 if nothing was waiting, 1 otherwise.
static int service(imu_data_t *data)
{
    if (!int_asserted()) {
        return 0;
    }
    return transfer(data, NULL, 0);
}

// Services packets until *flag is set, *count is nonzero or the timeout passes.
// Returns whether the sensor sent anything at all.
static bool service_until(const volatile bool *flag, const size_t *count, uint32_t timeout_ms)
{
    bool answered = false;
    const absolute_time_t deadline = make_timeout_time_ms(timeout_ms);
    while (!time_reached(deadline)) {
        if ((flag && *flag) || (count && *count > 0)) {
            break;
        }
        const int result = service(&scratch);
        if (result > 0) {
            answered = true;
        } else {
            sleep_ms(1);
        }
    }
    return answered;
}

// ---- Public API ------------------------------------------------------------------

imu_status_t imu_init(void)
{
    init_pins();
    initialized = false;
    unexpected_reset = false;
    reset_complete = false;
    product_id_count = 0;
    memset(tx_sequence, 0, sizeof tx_sequence);

    // Hardware reset. The sensor latches SPI mode from PS0 (WAKE, held high) and
    // PS1 (tied high) as RST rises, then sends an advertisement and "reset complete".
    gpio_put(IMU_PIN_RST, 0);
    sleep_ms(10);
    gpio_put(IMU_PIN_RST, 1);

    bool answered = service_until((const volatile bool *)&reset_complete, NULL, STARTUP_TIMEOUT_MS);
    if (!reset_complete) {
        // Missed the startup packets: ask the sensor to reset itself.
        const uint8_t reset[] = {EXECUTABLE_RESET};
        if (write_packet(CHANNEL_EXECUTABLE, reset, sizeof reset)) {
            answered = true;
        }
        answered |= service_until((const volatile bool *)&reset_complete, NULL, STARTUP_TIMEOUT_MS);
    }
    if (!answered) {
        return IMU_ERR_NO_RESPONSE;
    }
    if (!reset_complete) {
        return IMU_ERR_NO_RESET;
    }

    const uint8_t request[] = {ID_PRODUCT_ID_REQUEST, 0};
    if (!write_packet(CHANNEL_CONTROL, request, sizeof request)) {
        return IMU_ERR_BUS;
    }
    service_until(NULL, &product_id_count, 1000);
    if (product_id_count == 0) {
        return IMU_ERR_NO_PRODUCT_ID;
    }
    // The remaining records can arrive in separate packets.
    service_until(NULL, NULL, 50);

    initialized = true;
    return IMU_OK;
}

const char *imu_status_name(imu_status_t status)
{
    switch (status) {
    case IMU_OK:
        return "ok";
    case IMU_ERR_NO_RESPONSE:
        return "sensor never pulled INT low";
    case IMU_ERR_NO_RESET:
        return "sensor never finished resetting";
    case IMU_ERR_NO_PRODUCT_ID:
        return "no reply to product ID request";
    case IMU_ERR_BUS:
        return "SPI error during setup";
    }
    return "unknown";
}

size_t imu_product_ids(const imu_product_id_t **ids)
{
    *ids = product_ids;
    return product_id_count;
}

bool imu_enable_report(imu_report_t report, uint32_t interval_us)
{
    uint8_t command[17] = {0};
    command[0] = ID_SET_FEATURE;
    command[1] = (uint8_t)report;
    // Bytes 2-4: flags and change sensitivity, unused. Bytes 5-8: report interval.
    command[5] = (uint8_t)interval_us;
    command[6] = (uint8_t)(interval_us >> 8);
    command[7] = (uint8_t)(interval_us >> 16);
    command[8] = (uint8_t)(interval_us >> 24);
    // Bytes 9-12: batch interval, 13-16: sensor-specific config. Both left at 0.
    return write_packet(CHANNEL_CONTROL, command, sizeof command);
}

int imu_poll(imu_data_t *data)
{
    got_sensor_report = false;
    const int result = service(data);
    if (result < 0) {
        return -1;
    }
    return got_sensor_report ? 1 : 0;
}

bool imu_was_reset(void)
{
    const bool was_reset = unexpected_reset;
    unexpected_reset = false;
    return was_reset;
}

void imu_quat_to_euler_deg(const imu_quat_t *q, float *roll, float *pitch, float *yaw)
{
    const float rad_to_deg = 57.2957795f;
    const float sin_pitch = 2.0f * (q->real * q->j - q->k * q->i);
    *roll = atan2f(2.0f * (q->real * q->i + q->j * q->k), 1.0f - 2.0f * (q->i * q->i + q->j * q->j)) *
            rad_to_deg;
    *pitch = asinf(fmaxf(-1.0f, fminf(1.0f, sin_pitch))) * rad_to_deg;
    *yaw = atan2f(2.0f * (q->real * q->k + q->i * q->j), 1.0f - 2.0f * (q->j * q->j + q->k * q->k)) *
           rad_to_deg;
}

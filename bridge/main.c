// Wireless serial console for the robot. Plug this Pico W into the laptop and
// open its serial port: everything the robot prints appears here, and lines
// typed here go to the robot as if typed over its own USB.
// Lines starting with '!' are for the bridge itself: `!id` and the `!ota ...`
// lines sent by .vscode/flash-ota.ps1 (see docs/protocol.md).
// Onboard LED: off = searching for the robot's Wi-Fi, blinking = joined but
// the robot isn't replying, solid = linked.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lwip/udp.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "protocol.h"

#define JOIN_RETRY_US 5000000u
#define KEEPALIVE_US 500000u
#define LINK_TIMEOUT_US 2000000u
#define LINE_IDLE_US 30000u  // "No line ending" monitors: send after 30 ms idle.

static struct udp_pcb *pcb;
static ip_addr_t robot_ip;
static volatile uint32_t robot_us;
static volatile bool have_robot;

// Received text is copied here by the Wi-Fi interrupt and printed by the main loop.
static char rx[4096];
static volatile unsigned rx_head, rx_tail;
static volatile bool ota_replied;
static volatile uint8_t ota_status;
static volatile uint32_t ota_value;

static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused, (void)addr, (void)port;
    static uint8_t data[1 + LINK_CONSOLE_MAX];
    const u16_t length = pbuf_copy_partial(p, data, sizeof data, 0);
    if (length == 6 && data[0] == LINK_OTA_REPLY) {
        uint32_t value;
        memcpy(&value, data + 2, 4);
        ota_status = data[1];
        ota_value = value;
        ota_replied = true;
    } else if (length >= 1 && data[0] == LINK_CONSOLE_OUT) {
        robot_us = time_us_32();
        have_robot = true;
        for (u16_t i = 1; i < length; ++i) {
            unsigned next = (rx_head + 1) % sizeof rx;
            if (next == rx_tail) break;
            rx[rx_head] = (char)data[i];
            rx_head = next;
        }
    }
    pbuf_free(p);
}

static void send_packet(const uint8_t *packet, unsigned length)
{
    if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) return;
    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)length, PBUF_RAM);
    if (p) {
        pbuf_take(p, packet, (u16_t)length);
        udp_sendto(pcb, p, &robot_ip, LINK_UDP_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

static void send_to_robot(const char *text, unsigned length)
{
    static uint8_t packet[1 + LINK_CONSOLE_MAX] = {LINK_CONSOLE_IN};
    if (length > LINK_CONSOLE_MAX) length = LINK_CONSOLE_MAX;
    memcpy(packet + 1, text, length);
    send_packet(packet, length + 1);
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Bridge commands. `!ota` lines become one OTA packet each; the robot's reply
// is printed as `!ota <status> <value>`, or `!ota timeout` after 2 s.
static void bridge_command(char *line)
{
    static uint8_t packet[5 + OTA_CHUNK];
    unsigned length = 0;
    if (strcmp(line, "!id") == 0) {
        puts("!bridge");
        return;
    } else if (strncmp(line, "!ota begin ", 11) == 0) {
        char *end;
        uint32_t size = strtoul(line + 11, &end, 10);
        uint32_t crc = strtoul(end, NULL, 16);
        packet[0] = LINK_OTA_BEGIN;
        memcpy(packet + 1, &size, 4);
        memcpy(packet + 5, &crc, 4);
        length = 9;
    } else if (strncmp(line, "!ota data ", 10) == 0) {
        char *hex;
        uint32_t offset = strtoul(line + 10, &hex, 10);
        while (*hex == ' ') ++hex;
        packet[0] = LINK_OTA_DATA;
        memcpy(packet + 1, &offset, 4);
        length = 5;
        for (; hex[0] && hex[1] && length < sizeof packet; hex += 2) {
            int hi = hex_digit(hex[0]), lo = hex_digit(hex[1]);
            if (hi < 0 || lo < 0) break;
            packet[length++] = (uint8_t)(hi << 4 | lo);
        }
    } else if (strcmp(line, "!ota end") == 0) {
        packet[0] = LINK_OTA_END;
        length = 1;
    } else {
        printf("!error unknown bridge command: %s\n", line);
        return;
    }
    ota_replied = false;
    send_packet(packet, length);
    const uint32_t start = time_us_32();
    while (!ota_replied && time_us_32() - start < 2000000) sleep_ms(1);
    if (ota_replied) printf("!ota %u %lu\n", ota_status, (unsigned long)ota_value);
    else puts("!ota timeout");
}

static bool linked(void)
{
    return have_robot && time_us_32() - robot_us < LINK_TIMEOUT_US;
}

int main(void)
{
    stdio_init_all();
    if (cyw43_arch_init()) {
        for (;;) {
            puts("[bridge] Wi-Fi chip failed to start");
            sleep_ms(1000);
        }
    }
    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);  // Power saving adds latency.
    ipaddr_aton(LINK_ROBOT_IP, &robot_ip);
    cyw43_arch_lwip_begin();
    pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, LINK_UDP_PORT);
    udp_recv(pcb, on_receive, NULL);
    cyw43_arch_lwip_end();

    static char line[32 + 2 * OTA_CHUNK];  // Long enough for an !ota data line.
    unsigned length = 0;
    uint32_t last_char = 0, last_send = 0, next_join = 0, last_note = 0;
    bool was_linked = false;
    for (;;) {
        uint32_t now = time_us_32();

        // Join, and rejoin if the robot stops answering (it may have rebooted).
        int status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
        bool stale = status == CYW43_LINK_UP && !linked() && have_robot;
        if ((status != CYW43_LINK_UP && status != CYW43_LINK_JOIN &&
             status != CYW43_LINK_NOIP) || stale) {
            if ((int32_t)(now - next_join) >= 0) {
                if (stale) {
                    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
                    have_robot = false;
                }
                cyw43_arch_wifi_connect_async(LINK_SSID, LINK_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
                next_join = now + JOIN_RETRY_US;
            }
        }

        // Robot output to the laptop.
        while (rx_tail != rx_head) {
            putchar(rx[rx_tail]);
            rx_tail = (rx_tail + 1) % sizeof rx;
        }

        // Laptop input to the robot, one complete line per packet.
        int c;
        while ((c = getchar_timeout_us(0)) >= 0) {
            last_char = now;
            if (c == '\r' || c == '\n') {
                if (length && line[0] == '!') {
                    line[length] = 0;
                    bridge_command(line);
                } else if (length) {
                    line[length++] = '\n';
                    send_to_robot(line, length);
                    last_send = now;
                }
                length = 0;
            } else if (length < sizeof line - 1) {
                line[length++] = (char)c;
            }
        }
        if (length && line[0] != '!' && now - last_char > LINE_IDLE_US) {
            line[length++] = '\n';
            send_to_robot(line, length);
            last_send = now;
            length = 0;
        }
        if (now - last_send > KEEPALIVE_US) {
            send_to_robot("", 0);  // Keepalive: tells the robot where to send output.
            last_send = now;
        }

        // Status notes and LED.
        bool up = linked();
        if (up != was_linked || (!up && now - last_note > 3000000)) {
            if (up) puts("[bridge] linked to robot");
            else printf("[bridge] %s\n", status == CYW43_LINK_UP ? "joined, robot not replying"
                                         : "searching for robot Wi-Fi " LINK_SSID);
            was_linked = up;
            last_note = now;
        }
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, up || (status == CYW43_LINK_UP &&
                                                          now / 250000 % 2));
        sleep_ms(2);
    }
}

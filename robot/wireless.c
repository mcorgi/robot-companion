#include "wireless.h"

#include <stdio.h>

#include "lwip/udp.h"
#include "pico/critical_section.h"
#include "pico/cyw43_arch.h"
#include "pico/stdio/driver.h"
#include "ota.h"

#define BRIDGE_TIMEOUT_US 2000000u

static struct udp_pcb *pcb;
static glove_state_t glove;
static robot_status_t status = {.type = LINK_ROBOT_STATUS};
static volatile uint32_t glove_us;
static volatile bool have_glove;

// Wireless console. Output is buffered here and sent by wireless_flush, so
// printf never touches lwIP. Input arrives in the receive interrupt.
static critical_section_t console_lock;
static char tx[2048], rx[256];
static unsigned tx_len, rx_head, rx_tail;
static ip_addr_t bridge_addr;
static u16_t bridge_port;
static volatile uint32_t bridge_us;
static volatile bool have_bridge;

// One OTA packet at a time: stored by the interrupt, handled by wireless_flush
// on core 1, where writing flash is safe. The bridge waits for each reply.
static uint8_t ota_packet[5 + OTA_CHUNK];
static volatile u16_t ota_length;
static ip_addr_t ota_addr;
static u16_t ota_port;

static bool bridge_fresh(void)
{
    return have_bridge && time_us_32() - bridge_us < BRIDGE_TIMEOUT_US;
}

static void console_out(const char *buf, int len)
{
    if (!bridge_fresh()) return;
    critical_section_enter_blocking(&console_lock);
    for (int i = 0; i < len && tx_len < sizeof tx; ++i) tx[tx_len++] = buf[i];
    critical_section_exit(&console_lock);
}

static int console_in(char *buf, int len)
{
    int n = 0;
    critical_section_enter_blocking(&console_lock);
    while (n < len && rx_tail != rx_head) {
        buf[n++] = rx[rx_tail];
        rx_tail = (rx_tail + 1) % sizeof rx;
    }
    critical_section_exit(&console_lock);
    return n ? n : PICO_ERROR_NO_DATA;
}

static stdio_driver_t console_driver = {.out_chars = console_out, .in_chars = console_in};

static void reply(const void *data, u16_t length, const ip_addr_t *addr, u16_t port)
{
    struct pbuf *r = pbuf_alloc(PBUF_TRANSPORT, length, PBUF_RAM);
    if (r) {
        pbuf_take(r, data, length);
        udp_sendto(pcb, r, addr, port);
        pbuf_free(r);
    }
}

// Runs in the Wi-Fi driver's interrupt on core 1. Glove packets are stored and
// answered with the robot's status; console packets feed stdin.
static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused;
    static uint8_t data[5 + OTA_CHUNK];  // Static: this runs on core 1's small stack.
    const u16_t length = pbuf_copy_partial(p, data, sizeof data, 0);
    if (length == sizeof glove &&
        link_decode(data, length, LINK_GLOVE_STATE, &glove, sizeof glove)) {
        glove_us = time_us_32();
        have_glove = true;
        reply(&status, sizeof status, addr, port);
    } else if (length >= 1 && data[0] == LINK_CONSOLE_IN) {
        ip_addr_copy(bridge_addr, *addr);
        bridge_port = port;
        bridge_us = time_us_32();
        have_bridge = true;
        if (length == 1) {
            // Answer the keepalive, so the bridge stays linked while the
            // console is quiet (it rejoins after 2 s without robot output).
            static const uint8_t alive = LINK_CONSOLE_OUT;
            reply(&alive, 1, addr, port);
        }
        critical_section_enter_blocking(&console_lock);
        for (u16_t i = 1; i < length; ++i) {
            unsigned next = (rx_head + 1) % sizeof rx;
            if (next == rx_tail) break;  // Full: drop the rest.
            rx[rx_head] = (char)data[i];
            rx_head = next;
        }
        critical_section_exit(&console_lock);
    } else if (length >= 1 && data[0] >= LINK_OTA_BEGIN && data[0] <= LINK_OTA_END &&
               ota_length == 0) {
        memcpy(ota_packet, data, length);
        ip_addr_copy(ota_addr, *addr);
        ota_port = port;
        ota_length = length;
    }
    pbuf_free(p);
}

static bool start_radio(void)
{
    if (cyw43_arch_init()) return false;
    cyw43_wifi_ap_set_channel(&cyw43_state, LINK_WIFI_CHANNEL);
    cyw43_arch_enable_ap_mode(LINK_SSID, LINK_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    cyw43_arch_lwip_begin();
    pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, LINK_UDP_PORT);
    udp_recv(pcb, on_receive, NULL);
    cyw43_arch_lwip_end();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);  // LED on: network is up.
    return true;
}

bool wireless_init(void)
{
    critical_section_init(&console_lock);
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    stdio_set_translate_crlf(&console_driver, false);  // The bridge adds CR itself.
#endif
    stdio_set_driver_enabled(&console_driver, true);
    return start_radio();
}

bool wireless_restart(void)
{
    if (pcb) {
        cyw43_arch_lwip_begin();
        udp_remove(pcb);
        pcb = NULL;
        cyw43_arch_lwip_end();
        cyw43_arch_deinit();
    }
    ota_length = 0;
    have_glove = have_bridge = false;
    return start_radio();
}

// A hung Wi-Fi chip ("[CYW43] STALL ... timeout") stops answering the driver.
// Asking for its MAC address is a real exchange with the chip, so three failed
// checks in a row (2 s apart) restart the radio. Also retries a failed start.
bool wireless_check(bool running)
{
    static int failures;
    uint8_t mac[6];
    if (running && cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_AP, mac) == 0) {
        failures = 0;
        return true;
    }
    if (running && ++failures < 3) return true;
    failures = 0;
    puts(running ? "[wifi] chip not responding: restarting Wi-Fi" : "[wifi] starting Wi-Fi");
    return wireless_restart();
}

void wireless_flush(void)
{
    if (!pcb) return;
    if (ota_length) {
        uint8_t answer[6];
        size_t n = ota_handle(ota_packet, ota_length, answer);
        cyw43_arch_lwip_begin();
        reply(answer, (u16_t)n, &ota_addr, ota_port);
        cyw43_arch_lwip_end();
        ota_length = 0;
    }
    static uint8_t packet[1 + LINK_CONSOLE_MAX] = {LINK_CONSOLE_OUT};
    for (;;) {
        critical_section_enter_blocking(&console_lock);
        unsigned n = tx_len < LINK_CONSOLE_MAX ? tx_len : LINK_CONSOLE_MAX;
        memcpy(packet + 1, tx, n);
        memmove(tx, tx + n, tx_len - n);
        tx_len -= n;
        critical_section_exit(&console_lock);
        if (n == 0 || !bridge_fresh()) return;
        cyw43_arch_lwip_begin();
        reply(packet, (u16_t)(n + 1), &bridge_addr, bridge_port);
        cyw43_arch_lwip_end();
    }
}

bool wireless_bridge_connected(void)
{
    return bridge_fresh();
}

// cyw43_arch_lwip_begin/end keep the receive interrupt out while copying.
uint32_t wireless_glove_age(glove_state_t *state)
{
    if (!have_glove) return UINT32_MAX;
    cyw43_arch_lwip_begin();
    *state = glove;
    const uint32_t age = time_us_32() - glove_us;
    cyw43_arch_lwip_end();
    return age;
}

void wireless_set_status(const robot_status_t *new_status)
{
    cyw43_arch_lwip_begin();
    status = *new_status;
    status.type = LINK_ROBOT_STATUS;
    cyw43_arch_lwip_end();
}

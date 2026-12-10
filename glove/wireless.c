#include "wireless.h"

#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

#include <stdio.h>
#include <string.h>

#define RETRY_US 5000000u
#define JOIN_TIMEOUT_US 20000000u
#define LEAVE_SETTLE_US 250000u

static struct udp_pcb *pcb;
static ip_addr_t robot_ip;
static robot_status_t reply;
static uint64_t reply_us;
static bool have_reply;
static uint64_t next_action_us;
static uint64_t join_deadline_us;
static bool join_next = true;
static const char *init_error = "radio-init-failed";
static int join_error;

// Robot console text, copied here by the Wi-Fi interrupt and printed by the
// main loop (the glove doubles as the bridge while plugged into the laptop).
static char console_rx[4096];
static volatile unsigned console_head, console_tail;
static volatile uint64_t console_us;
static volatile bool ota_replied;
static volatile uint8_t ota_status;
static volatile uint32_t ota_value;

static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused, (void)addr, (void)port;
    static uint8_t data[1 + LINK_CONSOLE_MAX];
    const u16_t length = pbuf_copy_partial(p, data, sizeof data, 0);
    if (length == sizeof reply &&
        link_decode(data, sizeof reply, LINK_ROBOT_STATUS, &reply, sizeof reply)) {
        reply_us = time_us_64();
        have_reply = true;
    } else if (length == 6 && data[0] == LINK_OTA_REPLY) {
        memcpy((void *)&ota_value, data + 2, 4);
        ota_status = data[1];
        ota_replied = true;
    } else if (length >= 1 && data[0] == LINK_CONSOLE_OUT) {
        console_us = time_us_64();
        for (u16_t i = 1; i < length; ++i) {
            const unsigned next = (console_head + 1) % sizeof console_rx;
            if (next == console_tail) break;  // Full: drop the rest.
            console_rx[console_head] = (char)data[i];
            console_head = next;
        }
    }
    pbuf_free(p);
}

bool wireless_init(void)
{
    if (cyw43_arch_init()) return false;
    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);  // Power saving adds latency.
    ipaddr_aton(LINK_ROBOT_IP, &robot_ip);
    init_error = "udp-init-failed";
    cyw43_arch_lwip_begin();
    pcb = udp_new();
    if (pcb && udp_bind(pcb, IP_ANY_TYPE, LINK_UDP_PORT) != ERR_OK) {
        udp_remove(pcb);
        pcb = NULL;
    }
    if (pcb) udp_recv(pcb, on_receive, NULL);
    cyw43_arch_lwip_end();
    return pcb != NULL;
}

bool wireless_restart(void)
{
    if (pcb) {
        cyw43_arch_lwip_begin();
        udp_remove(pcb);
        pcb = NULL;
        cyw43_arch_lwip_end();
    }
    cyw43_arch_deinit();
    have_reply = false;
    join_next = true;
    join_error = 0;
    next_action_us = join_deadline_us = 0;
    return wireless_init();
}

// A hung Wi-Fi chip ("[CYW43] STALL ... timeout") stops answering the driver.
// Asking for its MAC address is a real exchange with the chip, so three failed
// checks in a row (2 s apart) restart the radio.
void wireless_check(void)
{
    static int failures;
    uint8_t mac[6];
    if (pcb && cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_STA, mac) == 0) {
        failures = 0;
        return;
    }
    if (++failures < 3) return;
    failures = 0;
    puts("[glove] Wi-Fi chip not responding: restarting Wi-Fi");
    wireless_restart();
}

bool wireless_joined(void)
{
    return pcb && cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP;
}

const char *wireless_status_name(void)
{
    if (!pcb) return init_error;
    if (join_error) return "join-request-failed";
    switch (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA)) {
        case CYW43_LINK_UP:      return "joined";
        case CYW43_LINK_JOIN:    return "joining";
        case CYW43_LINK_NOIP:    return "no-ip";
        case CYW43_LINK_NONET:   return "ssid-not-found";
        case CYW43_LINK_BADAUTH: return "auth-failed";
        case CYW43_LINK_FAIL:    return "join-failed";
        default:                 return "disconnected";
    }
}

void wireless_poll(void)
{
    if (!pcb || time_us_64() < next_action_us) return;

    // A rebooted AP may disappear without the driver reporting a disconnect.
    // A valid UDP reply proves that the association is still usable.
    cyw43_arch_lwip_begin();
    const uint64_t now = time_us_64();
    const uint64_t reply_deadline = reply_us + RETRY_US;
    const bool responsive = have_reply && now < reply_deadline;
    cyw43_arch_lwip_end();
    const int status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    if (responsive) {
        join_next = false;
        join_deadline_us = 0;
        next_action_us = reply_deadline;
    } else if (join_next || status <= CYW43_LINK_DOWN || join_error) {
        join_error = cyw43_arch_wifi_connect_async(LINK_SSID, LINK_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
        join_next = false;
        join_deadline_us = time_us_64() + JOIN_TIMEOUT_US;
        next_action_us = time_us_64() + RETRY_US;
    } else if ((status == CYW43_LINK_JOIN || status == CYW43_LINK_NOIP) && now < join_deadline_us) {
        // Scanning and WPA association can span several five-second retry intervals.
        next_action_us = now + RETRY_US;
    } else if (status == CYW43_LINK_UP && join_deadline_us) {
        // Give a newly established association time to resolve ARP and exchange UDP.
        join_deadline_us = 0;
        next_action_us = time_us_64() + RETRY_US;
    } else {
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        join_next = true;
        next_action_us = time_us_64() + LEAVE_SETTLE_US;
    }
}

static void send_packet(const void *data, unsigned length)
{
    if (!wireless_joined()) return;
    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)length, PBUF_RAM);
    if (p) {
        pbuf_take(p, data, (u16_t)length);
        udp_sendto(pcb, p, &robot_ip, LINK_UDP_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

bool wireless_ota_exchange(const void *packet, unsigned length, uint8_t *status, uint32_t *value)
{
    ota_replied = false;
    send_packet(packet, length);
    const uint32_t start = time_us_32();
    while (!ota_replied && time_us_32() - start < 2000000) sleep_ms(1);
    if (!ota_replied) return false;
    *status = ota_status;
    *value = ota_value;
    return true;
}

void wireless_send(const glove_state_t *state)
{
    send_packet(state, sizeof *state);
}

void wireless_console_send(const char *text, unsigned length)
{
    static uint8_t packet[1 + LINK_CONSOLE_MAX] = {LINK_CONSOLE_IN};
    if (length > LINK_CONSOLE_MAX) length = LINK_CONSOLE_MAX;
    memcpy(packet + 1, text, length);
    send_packet(packet, length + 1);
}

int wireless_console_getc(void)
{
    if (console_tail == console_head) return -1;
    const char c = console_rx[console_tail];
    console_tail = (console_tail + 1) % sizeof console_rx;
    return (unsigned char)c;
}

uint32_t wireless_console_age(void)
{
    cyw43_arch_lwip_begin();
    const uint64_t at = console_us;
    cyw43_arch_lwip_end();
    if (!at) return UINT32_MAX;
    const uint64_t age = time_us_64() - at;
    return age < UINT32_MAX ? (uint32_t)age : UINT32_MAX;
}

uint32_t wireless_reply_age(robot_status_t *status)
{
    if (!pcb) return UINT32_MAX;
    cyw43_arch_lwip_begin();  // Keeps the receive interrupt out while copying.
    *status = reply;
    const uint64_t age = have_reply ? time_us_64() - reply_us : UINT64_MAX;
    cyw43_arch_lwip_end();
    return age < UINT32_MAX ? (uint32_t)age : UINT32_MAX;
}

void wireless_set_led(bool on)
{
    if (pcb) cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
}

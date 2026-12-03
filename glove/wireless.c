#include "wireless.h"

#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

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

static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused, (void)addr, (void)port;
    uint8_t data[sizeof reply];
    if (p->tot_len == sizeof data && pbuf_copy_partial(p, data, sizeof data, 0) == sizeof data &&
        link_decode(data, sizeof data, LINK_ROBOT_STATUS, &reply, sizeof reply)) {
        reply_us = time_us_64();
        have_reply = true;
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

void wireless_send(const glove_state_t *state)
{
    if (!wireless_joined()) return;
    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof *state, PBUF_RAM);
    if (p) {
        pbuf_take(p, state, sizeof *state);
        udp_sendto(pcb, p, &robot_ip, LINK_UDP_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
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

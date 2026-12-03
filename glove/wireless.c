#include "wireless.h"

#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

#define RETRY_US 5000000u

static struct udp_pcb *pcb;
static ip_addr_t robot_ip;
static robot_status_t reply;
static volatile uint32_t reply_us;
static volatile bool have_reply;
static uint32_t last_attempt_us;

static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused, (void)addr, (void)port;
    uint8_t data[sizeof reply];
    if (p->tot_len == sizeof data && pbuf_copy_partial(p, data, sizeof data, 0) == sizeof data &&
        link_decode(data, sizeof data, LINK_ROBOT_STATUS, &reply, sizeof reply)) {
        reply_us = time_us_32();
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
    cyw43_arch_lwip_begin();
    pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, LINK_UDP_PORT);
    udp_recv(pcb, on_receive, NULL);
    cyw43_arch_lwip_end();
    last_attempt_us = time_us_32() - RETRY_US;
    return true;
}

bool wireless_joined(void)
{
    return cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP;
}

void wireless_poll(void)
{
    const int status = cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA);
    const bool busy = status == CYW43_LINK_JOIN || status == CYW43_LINK_NOIP;
    if (!busy && !wireless_joined() && time_us_32() - last_attempt_us >= RETRY_US) {
        cyw43_arch_wifi_connect_async(LINK_SSID, LINK_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
        last_attempt_us = time_us_32();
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
    if (!have_reply) return UINT32_MAX;
    cyw43_arch_lwip_begin();  // Keeps the receive interrupt out while copying.
    *status = reply;
    const uint32_t age = time_us_32() - reply_us;
    cyw43_arch_lwip_end();
    return age;
}

void wireless_set_led(bool on)
{
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
}

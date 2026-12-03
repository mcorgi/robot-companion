#include "wireless.h"

#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

static struct udp_pcb *pcb;
static glove_state_t glove;
static robot_status_t status = {.type = LINK_ROBOT_STATUS};
static volatile uint32_t glove_us;
static volatile bool have_glove;

// Runs in the Wi-Fi driver's interrupt on core 1. Stores the glove packet and
// replies to its sender with the robot's status.
static void on_receive(void *arg, struct udp_pcb *unused, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    (void)arg, (void)unused;
    uint8_t data[sizeof glove];
    if (p->tot_len == sizeof data && pbuf_copy_partial(p, data, sizeof data, 0) == sizeof data &&
        link_decode(data, sizeof data, LINK_GLOVE_STATE, &glove, sizeof glove)) {
        glove_us = time_us_32();
        have_glove = true;
        struct pbuf *r = pbuf_alloc(PBUF_TRANSPORT, sizeof status, PBUF_RAM);
        if (r) {
            pbuf_take(r, &status, sizeof status);
            udp_sendto(pcb, r, addr, port);
            pbuf_free(r);
        }
    }
    pbuf_free(p);
}

bool wireless_init(void)
{
    if (cyw43_arch_init()) return false;
    cyw43_arch_enable_ap_mode(LINK_SSID, LINK_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    cyw43_arch_lwip_begin();
    pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, LINK_UDP_PORT);
    udp_recv(pcb, on_receive, NULL);
    cyw43_arch_lwip_end();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);  // LED on: network is up.
    return true;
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

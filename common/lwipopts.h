#ifndef LWIPOPTS_H
#define LWIPOPTS_H

// lwIP settings shared by every board. All use the Pico SDK's
// pico_cyw43_arch_lwip_threadsafe_background, so lwIP runs without an RTOS.
// Every link is UDP.

#define NO_SYS 1
#define LWIP_SOCKET 0
#define LWIP_NETCONN 0
#define MEM_LIBC_MALLOC 0
#define MEM_ALIGNMENT 4
#define MEM_SIZE 4000
#define MEMP_NUM_UDP_PCB 4
#define MEMP_NUM_ARP_QUEUE 10
#define PBUF_POOL_SIZE 16
#define LWIP_ARP 1
#define LWIP_ETHERNET 1
#define LWIP_ICMP 1
#define LWIP_RAW 0
#define LWIP_UDP 1
#define LWIP_TCP 0
#define LWIP_IPV4 1
#define LWIP_IPV6 0
#define LWIP_DHCP 0         // The glove and bridge use fixed addresses.
#define LWIP_DNS 0
#define LWIP_NETIF_STATUS_CALLBACK 1
#define LWIP_NETIF_LINK_CALLBACK 1
#define LWIP_NETIF_HOSTNAME 1
#define LWIP_NETIF_TX_SINGLE_PBUF 1
#define LWIP_CHKSUM_ALGORITHM 3
#define LWIP_STATS 0
#define LWIP_STATS_DISPLAY 0

#endif

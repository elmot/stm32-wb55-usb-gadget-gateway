/*
 * USB CDC-NCM gadget Ethernet and IPv4/DHCPv4 network bring-up
 */

#ifndef STM32WB55_GATEWAY_USB_NET_H
#define STM32WB55_GATEWAY_USB_NET_H

/**
 * Initialize and enable the USB Device Next stack with the CDC-NCM class,
 * and configure the associated Ethernet network interface (DHCPv4 client
 * when CONFIG_APP_NET_DHCPV4=y, or static IPv4 otherwise).
 *
 * @return 0 on success, negative errno on failure.
 */
int usb_net_init(void);

#endif /* STM32WB55_GATEWAY_USB_NET_H */

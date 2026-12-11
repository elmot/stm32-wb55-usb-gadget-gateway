/*
 * USB CDC-NCM gadget Ethernet and IPv4/DHCPv4 network bring-up
 */

#include "usb_net.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/dhcpv4.h>
#include <zephyr/usb/usbd.h>

LOG_MODULE_REGISTER(usb_net, LOG_LEVEL_INF);

#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led2))
static const struct gpio_dt_spec net_err_led = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static bool net_err_led_ready;

static void net_err_led_init(void)
{
	/* Start ON (red) until Ethernet is UP and an IPv4 address is assigned. */
	if (gpio_is_ready_dt(&net_err_led) &&
	    gpio_pin_configure_dt(&net_err_led, GPIO_OUTPUT_ACTIVE) == 0) {
		net_err_led_ready = true;
	}
}

static void net_err_led_set(bool on)
{
	if (net_err_led_ready) {
		(void)gpio_pin_set_dt(&net_err_led, on ? 1 : 0);
	}
}
#else
static inline void net_err_led_init(void) {}
static inline void net_err_led_set(bool on) { ARG_UNUSED(on); }
#endif

static bool iface_has_ipv4_addr(struct net_if *iface)
{
	struct net_if_config *cfg = net_if_get_config(iface);

	if (cfg->ip.ipv4 == NULL) {
		return false;
	}

	for (int i = 0; i < NET_IF_MAX_IPV4_ADDR; i++) {
		if (cfg->ip.ipv4->unicast[i].ipv4.is_used) {
			return true;
		}
	}

	return false;
}

static void update_net_err_led(struct net_if *iface)
{
	bool ready = (iface != NULL) && net_if_is_up(iface) && iface_has_ipv4_addr(iface);

	net_err_led_set(!ready);
}

static const char *const usbd_blocklist[] = {
	"dfu_dfu",
	NULL,
};

USBD_DEVICE_DEFINE(gateway_usbd,
		   DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
		   CONFIG_APP_USBD_VID,
		   CONFIG_APP_USBD_PID);

USBD_DESC_LANG_DEFINE(gateway_lang);
USBD_DESC_MANUFACTURER_DEFINE(gateway_mfr, CONFIG_APP_USBD_MANUFACTURER);
USBD_DESC_PRODUCT_DEFINE(gateway_product, CONFIG_APP_USBD_PRODUCT);
IF_ENABLED(CONFIG_HWINFO, (USBD_DESC_SERIAL_NUMBER_DEFINE(gateway_sn)));

USBD_DESC_CONFIG_DEFINE(fs_cfg_desc, "CDC-NCM Ethernet Configuration");

static const uint8_t usbd_attributes =
	(IS_ENABLED(CONFIG_APP_USBD_SELF_POWERED) ? USB_SCD_SELF_POWERED : 0U);

USBD_CONFIGURATION_DEFINE(gateway_fs_config,
			  usbd_attributes,
			  CONFIG_APP_USBD_MAX_POWER,
			  &fs_cfg_desc);

static struct net_mgmt_event_callback ipv4_mgmt_cb;
static struct net_mgmt_event_callback if_mgmt_cb;

static void usbd_msg_cb(struct usbd_context *const ctx,
			const struct usbd_msg *msg)
{
	LOG_INF("USBD event: %s", usbd_msg_type_string(msg->type));

	if (usbd_can_detect_vbus(ctx)) {
		if (msg->type == USBD_MSG_VBUS_READY) {
			int err = usbd_enable(ctx);

			if (err != 0) {
				LOG_ERR("Failed to enable USB device (%d)", err);
			}
		} else if (msg->type == USBD_MSG_VBUS_REMOVED) {
			int err = usbd_disable(ctx);

			if (err != 0) {
				LOG_ERR("Failed to disable USB device (%d)", err);
			}
		}
	}
}

static void ipv4_event_handler(struct net_mgmt_event_callback *cb,
			       uint64_t mgmt_event,
			       struct net_if *iface)
{
	ARG_UNUSED(cb);

	if (mgmt_event == NET_EVENT_IPV4_ADDR_ADD) {
		update_net_err_led(iface);

#if defined(CONFIG_LOG)
		struct net_if_config *cfg = net_if_get_config(iface);

		if (cfg->ip.ipv4 == NULL) {
			return;
		}

		for (int i = 0; i < NET_IF_MAX_IPV4_ADDR; i++) {
			struct net_if_addr_ipv4 *u = &cfg->ip.ipv4->unicast[i];
			char addr_buf[NET_IPV4_ADDR_LEN];
			char mask_buf[NET_IPV4_ADDR_LEN];
			char gw_buf[NET_IPV4_ADDR_LEN];

			if (!u->ipv4.is_used) {
				continue;
			}

			LOG_INF("IPv4 configured (%s): addr=%s mask=%s gw=%s",
				(u->ipv4.addr_type == NET_ADDR_DHCP) ? "DHCP" : "static",
				net_addr_ntop(NET_AF_INET,
					      &u->ipv4.address.in_addr,
					      addr_buf, sizeof(addr_buf)),
				net_addr_ntop(NET_AF_INET,
					      &u->netmask,
					      mask_buf, sizeof(mask_buf)),
				net_addr_ntop(NET_AF_INET,
					      &cfg->ip.ipv4->gw,
					      gw_buf, sizeof(gw_buf)));
		}
#endif
	} else if (mgmt_event == NET_EVENT_IPV4_ADDR_DEL) {
		LOG_INF("IPv4 address removed");
		update_net_err_led(iface);
	}
}

static void if_event_handler(struct net_mgmt_event_callback *cb,
			     uint64_t mgmt_event,
			     struct net_if *iface)
{
	ARG_UNUSED(cb);

	if (mgmt_event == NET_EVENT_IF_UP) {
		LOG_INF("USB Ethernet interface UP");
		update_net_err_led(iface);
	} else if (mgmt_event == NET_EVENT_IF_DOWN) {
		LOG_INF("USB Ethernet interface DOWN");
		update_net_err_led(iface);
	}
}

static int init_usbd_stack(void)
{
	int err;

	err = usbd_add_descriptor(&gateway_usbd, &gateway_lang);
	if (err != 0) {
		LOG_ERR("Failed to add language descriptor (%d)", err);
		return err;
	}

	err = usbd_add_descriptor(&gateway_usbd, &gateway_mfr);
	if (err != 0) {
		LOG_ERR("Failed to add manufacturer descriptor (%d)", err);
		return err;
	}

	err = usbd_add_descriptor(&gateway_usbd, &gateway_product);
	if (err != 0) {
		LOG_ERR("Failed to add product descriptor (%d)", err);
		return err;
	}

	IF_ENABLED(CONFIG_HWINFO, (
		err = usbd_add_descriptor(&gateway_usbd, &gateway_sn);
		if (err != 0) {
			LOG_ERR("Failed to add serial number descriptor (%d)", err);
			return err;
		}
	))

	err = usbd_add_configuration(&gateway_usbd, USBD_SPEED_FS, &gateway_fs_config);
	if (err != 0) {
		LOG_ERR("Failed to add FS configuration (%d)", err);
		return err;
	}

	err = usbd_register_all_classes(&gateway_usbd, USBD_SPEED_FS, 1, usbd_blocklist);
	if (err != 0) {
		LOG_ERR("Failed to register USB classes (%d)", err);
		return err;
	}

	/* CDC-NCM uses an Interface Association Descriptor (IAD). */
	err = usbd_device_set_code_triple(&gateway_usbd, USBD_SPEED_FS,
					  USB_BCC_MISCELLANEOUS, 0x02, 0x01);
	if (err != 0) {
		LOG_ERR("Failed to set USB device code triple (%d)", err);
		return err;
	}

	usbd_self_powered(&gateway_usbd,
			  (usbd_attributes & USB_SCD_SELF_POWERED) != 0U);

	err = usbd_msg_register_cb(&gateway_usbd, usbd_msg_cb);
	if (err != 0) {
		LOG_ERR("Failed to register USBD message callback (%d)", err);
		return err;
	}

	err = usbd_init(&gateway_usbd);
	if (err != 0) {
		LOG_ERR("Failed to initialize USBD (%d)", err);
		return err;
	}

	if (!usbd_can_detect_vbus(&gateway_usbd)) {
		err = usbd_enable(&gateway_usbd);
		if (err != 0) {
			LOG_ERR("Failed to enable USBD (%d)", err);
			return err;
		}
	}

	return 0;
}

static int configure_network_interface(void)
{
	struct net_if *iface = NULL;

#if DT_NODE_EXISTS(DT_NODELABEL(cdc_ncm_eth0))
	iface = net_if_lookup_by_dev(DEVICE_DT_GET(DT_NODELABEL(cdc_ncm_eth0)));
#endif
	if (iface == NULL) {
		iface = net_if_get_default();
	}

	if (iface == NULL) {
		LOG_ERR("No USB Ethernet network interface available");
		return -ENODEV;
	}

	net_mgmt_init_event_callback(&ipv4_mgmt_cb, ipv4_event_handler,
				     NET_EVENT_IPV4_ADDR_ADD |
				     NET_EVENT_IPV4_ADDR_DEL);
	net_mgmt_add_event_callback(&ipv4_mgmt_cb);

	net_mgmt_init_event_callback(&if_mgmt_cb, if_event_handler,
				     NET_EVENT_IF_UP |
				     NET_EVENT_IF_DOWN);
	net_mgmt_add_event_callback(&if_mgmt_cb);

#if defined(CONFIG_APP_NET_DHCPV4)
	LOG_INF("Starting DHCPv4 client on interface %d (%s)",
		net_if_get_by_iface(iface),
		net_if_get_device(iface)->name);
	net_dhcpv4_start(iface);
	update_net_err_led(iface);
	return 0;
#else
	struct net_in_addr addr;
	struct net_in_addr mask;
	struct net_in_addr gw;

	if (net_addr_pton(NET_AF_INET, CONFIG_APP_NET_STATIC_IPV4_ADDR, &addr) < 0 ||
	    net_addr_pton(NET_AF_INET, CONFIG_APP_NET_STATIC_IPV4_NETMASK, &mask) < 0 ||
	    net_addr_pton(NET_AF_INET, CONFIG_APP_NET_STATIC_IPV4_GW, &gw) < 0) {
		LOG_ERR("Invalid static IPv4 configuration");
		return -EINVAL;
	}

	if (net_if_ipv4_addr_add(iface, &addr, NET_ADDR_MANUAL, 0) == NULL) {
		LOG_ERR("Failed to add static IPv4 address");
		return -ENOMEM;
	}

	(void)net_if_ipv4_set_netmask_by_addr(iface, &addr, &mask);
	net_if_ipv4_set_gw(iface, &gw);

	LOG_INF("Configured static IPv4 on interface %d", net_if_get_by_iface(iface));
	update_net_err_led(iface);
	return 0;
#endif
}

int usb_net_init(void)
{
	int err;

	net_err_led_init();

	err = init_usbd_stack();
	if (err != 0) {
		return err;
	}

	return configure_network_interface();
}

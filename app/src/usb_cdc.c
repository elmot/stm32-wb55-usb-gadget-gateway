/*
 * Composite USB CDC-ACM device manager (3 independent virtual UARTs)
 */

#include "usb_cdc.h"

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usbd.h>

LOG_MODULE_REGISTER(usb_cdc, LOG_LEVEL_INF);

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

USBD_DESC_CONFIG_DEFINE(fs_cfg_desc, "3x CDC-ACM Gateway Configuration");

static const uint8_t usbd_attributes =
	(IS_ENABLED(CONFIG_APP_USBD_SELF_POWERED) ? USB_SCD_SELF_POWERED : 0U);

USBD_CONFIGURATION_DEFINE(gateway_fs_config,
			  usbd_attributes,
			  CONFIG_APP_USBD_MAX_POWER,
			  &fs_cfg_desc);

struct cdc_port_slot {
	const struct device *dev;
	usb_cdc_conn_cb_t conn_cb;
	usb_cdc_line_coding_cb_t line_coding_cb;
	atomic_t connected;
};

static struct cdc_port_slot port_slots[USB_CDC_PORT_COUNT];

void usb_cdc_register_port(enum usb_cdc_port port,
			   const struct device *dev,
			   usb_cdc_conn_cb_t conn_cb,
			   usb_cdc_line_coding_cb_t line_coding_cb)
{
	if (port >= USB_CDC_PORT_COUNT) {
		return;
	}

	port_slots[port].dev = dev;
	port_slots[port].conn_cb = conn_cb;
	port_slots[port].line_coding_cb = line_coding_cb;
	atomic_set(&port_slots[port].connected, 0);
}

bool usb_cdc_is_connected(enum usb_cdc_port port)
{
	if (port >= USB_CDC_PORT_COUNT) {
		return false;
	}

	return atomic_get(&port_slots[port].connected) != 0;
}

static void set_port_connected(enum usb_cdc_port port, bool connected)
{
	atomic_val_t prev = atomic_set(&port_slots[port].connected, connected ? 1 : 0);

	if ((prev != 0) != connected) {
		LOG_INF("Virtual UART %d %s", (int)port + 1,
			connected ? "connected (DTR=1)" : "disconnected");
		if (port_slots[port].conn_cb != NULL) {
			port_slots[port].conn_cb(connected);
		}
	}
}

static void disconnect_all_ports(void)
{
	for (int i = 0; i < USB_CDC_PORT_COUNT; i++) {
		set_port_connected((enum usb_cdc_port)i, false);
	}
}

static int find_port_by_dev(const struct device *dev)
{
	if (dev == NULL) {
		return -1;
	}

	for (int i = 0; i < USB_CDC_PORT_COUNT; i++) {
		if (port_slots[i].dev == dev) {
			return i;
		}
	}

	return -1;
}

static void usbd_msg_cb(struct usbd_context *const ctx,
			const struct usbd_msg *msg)
{
	LOG_DBG("USBD event: %s", usbd_msg_type_string(msg->type));

	switch (msg->type) {
	case USBD_MSG_VBUS_READY:
		if (usbd_can_detect_vbus(ctx)) {
			int err = usbd_enable(ctx);

			if (err != 0) {
				LOG_ERR("Failed to enable USB device (%d)", err);
			}
		}
		break;

	case USBD_MSG_VBUS_REMOVED:
		disconnect_all_ports();
		if (usbd_can_detect_vbus(ctx)) {
			int err = usbd_disable(ctx);

			if (err != 0) {
				LOG_ERR("Failed to disable USB device (%d)", err);
			}
		}
		break;

	case USBD_MSG_RESET:
	case USBD_MSG_SUSPEND:
		disconnect_all_ports();
		break;

	case USBD_MSG_CDC_ACM_CONTROL_LINE_STATE: {
		int idx = find_port_by_dev(msg->dev);

		if (idx >= 0) {
			uint32_t dtr = 0U;

			if (uart_line_ctrl_get(msg->dev, UART_LINE_CTRL_DTR, &dtr) == 0) {
				set_port_connected((enum usb_cdc_port)idx, dtr != 0U);
			}
		}
		break;
	}

	case USBD_MSG_CDC_ACM_LINE_CODING: {
		int idx = find_port_by_dev(msg->dev);

		if (idx >= 0 && port_slots[idx].line_coding_cb != NULL) {
			port_slots[idx].line_coding_cb(msg->dev);
		}
		break;
	}

	default:
		break;
	}
}

int usb_cdc_init(void)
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

	/* Composite device with multiple CDC-ACM Interface Association Descriptors (IAD). */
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

	LOG_INF("Composite USB 3x CDC-ACM device initialized");
	return 0;
}

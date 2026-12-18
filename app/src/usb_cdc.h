/*
 * Composite USB CDC-ACM device manager (3 independent virtual UARTs)
 *
 *   - USB_CDC_PORT_RCP  (Virtual UART 1 / ttyACM0): Thread RCP Spinel HDLC
 *   - USB_CDC_PORT_UART (Virtual UART 2 / ttyACM1): USB <-> physical USART1
 *   - USB_CDC_PORT_TOF  (Virtual UART 3 / ttyACM2): VL53L1X ToF NDJSON
 */

#ifndef APP_USB_CDC_H_
#define APP_USB_CDC_H_

#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>

/* Thread RCP outranks ToF sensor streaming; lower number = higher priority. */
#define GATE_BRIDGE_THREAD_PRIORITY K_PRIO_PREEMPT(7)
#define GATE_TOF_THREAD_PRIORITY    K_PRIO_PREEMPT(8)

enum usb_cdc_port {
	USB_CDC_PORT_RCP = 0,
	USB_CDC_PORT_UART = 1,
	USB_CDC_PORT_TOF = 2,
	USB_CDC_PORT_COUNT = 3,
};

typedef void (*usb_cdc_conn_cb_t)(bool connected);
typedef void (*usb_cdc_line_coding_cb_t)(const struct device *cdc_dev);

/**
 * Register a virtual UART device and optional connection / line-coding callbacks.
 * Call before usb_cdc_init() so no initial host events are missed.
 */
void usb_cdc_register_port(enum usb_cdc_port port,
			   const struct device *dev,
			   usb_cdc_conn_cb_t conn_cb,
			   usb_cdc_line_coding_cb_t line_coding_cb);

/**
 * Initialize and enable the composite USB CDC-ACM device stack.
 *
 * @return 0 on success, negative errno on failure.
 */
int usb_cdc_init(void);

/**
 * Query whether the host currently has @p port open (USB active and DTR asserted).
 */
bool usb_cdc_is_connected(enum usb_cdc_port port);

#endif /* APP_USB_CDC_H_ */

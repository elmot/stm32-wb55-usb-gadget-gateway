/*
 * Bidirectional interrupt-driven USB CDC-ACM (Virtual UART 2 / ttyACM1) <->
 * physical USART1 bridge with dynamic host line-coding propagation.
 */

#include "uart_usb_gate.h"
#include "usb_cdc.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(uart_usb_gate, LOG_LEVEL_INF);

#define UART_GATE_NODE DT_ALIAS(uart_gate)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(UART_GATE_NODE),
	     "Devicetree alias 'uart-gate' must point to an enabled UART");

#define USB_UART_NODE DT_ALIAS(usb_uart)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(USB_UART_NODE),
	     "Devicetree alias 'usb-uart' must point to an enabled CDC-ACM UART");

#define UART_ISR_CHUNK_SIZE 32
#define USB_ISR_CHUNK_SIZE  64

#define UART_MIN_BAUDRATE   300U
#define UART_MAX_BAUDRATE   4000000U

static const struct device *const uart_dev = DEVICE_DT_GET(UART_GATE_NODE);
static const struct device *const cdc_dev = DEVICE_DT_GET(USB_UART_NODE);

/* Physical USART1 RX -> USB host */
RING_BUF_DECLARE(uart_to_usb_ring, CONFIG_APP_UART_RX_RING_BUF_SIZE);
/* USB host -> physical USART1 TX */
RING_BUF_DECLARE(usb_to_uart_ring, CONFIG_APP_UART_TX_RING_BUF_SIZE);

static atomic_t usb_connected = ATOMIC_INIT(0);
static atomic_t uart_rx_dropped = ATOMIC_INIT(0);
static atomic_t uart_rx_overruns = ATOMIC_INIT(0);
static atomic_t usb_rx_dropped = ATOMIC_INIT(0);

static void apply_line_coding_work_handler(struct k_work *work);
static K_WORK_DEFINE(apply_line_coding_work, apply_line_coding_work_handler);

static void apply_line_coding_work_handler(struct k_work *work)
{
	struct uart_config cfg;
	int err;

	ARG_UNUSED(work);

	err = uart_config_get(cdc_dev, &cfg);
	if (err < 0) {
		LOG_WRN("Failed to read CDC-ACM line coding (%d)", err);
		return;
	}

	if (cfg.baudrate < UART_MIN_BAUDRATE || cfg.baudrate > UART_MAX_BAUDRATE) {
		LOG_WRN("Ignoring out-of-range host baudrate %u", cfg.baudrate);
		return;
	}

	/* Physical USART1 (PB6/PB7) has no RTS/CTS hardware flow control pins. */
	cfg.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;

	uart_irq_rx_disable(uart_dev);
	uart_irq_tx_disable(uart_dev);

	err = uart_configure(uart_dev, &cfg);
	if (err < 0) {
		LOG_WRN("Failed to configure USART1 (%u baud, err=%d)", cfg.baudrate, err);
	} else {
		LOG_INF("USART1 configured from USB host: %u baud (parity=%u, stop=%u, bits=%u)",
			cfg.baudrate, cfg.parity, cfg.stop_bits, cfg.data_bits);
	}

	uart_irq_rx_enable(uart_dev);
	if (!ring_buf_is_empty(&usb_to_uart_ring)) {
		uart_irq_tx_enable(uart_dev);
	}
}

static void on_uart_line_coding(const struct device *dev)
{
	ARG_UNUSED(dev);
	(void)k_work_submit(&apply_line_coding_work);
}

static void uart_isr_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (true) {
		/*
		 * With a user callback installed, the STM32 driver does not clear
		 * UART error flags. A latched ORE keeps the USART IRQ asserted
		 * (RXNEIE also enables the overrun interrupt) while
		 * uart_irq_is_pending() reports nothing, so the ISR would re-enter
		 * forever. Clear ORE/FE/NE/PE on every pass.
		 */
		int uart_err = uart_err_check(dev);

		if (uart_err > 0 && (uart_err & UART_ERROR_OVERRUN) != 0) {
			atomic_inc(&uart_rx_overruns);
		}

		uart_irq_update(dev);
		if (uart_irq_is_pending(dev) <= 0) {
			break;
		}

		if (uart_irq_rx_ready(dev) > 0) {
			uint8_t chunk[UART_ISR_CHUNK_SIZE];
			bool active = (atomic_get(&usb_connected) != 0);
			bool pushed = false;
			int rd;

			while ((rd = uart_fifo_read(dev, chunk, sizeof(chunk))) > 0) {
				if (!active) {
					continue;
				}

				uint32_t written = ring_buf_put(&uart_to_usb_ring, chunk,
								(uint32_t)rd);

				if (written > 0U) {
					pushed = true;
				}
				if (written < (uint32_t)rd) {
					atomic_add(&uart_rx_dropped,
						   (atomic_val_t)(rd - (int)written));
				}
			}

			if (pushed) {
				uart_irq_tx_enable(cdc_dev);
			}
		}

		if (uart_irq_tx_ready(dev) > 0) {
			uint8_t *data;
			uint32_t avail = ring_buf_get_ptr(&usb_to_uart_ring, &data, 0U);

			if (avail == 0U) {
				uart_irq_tx_disable(dev);
			} else {
				uint32_t to_send = MIN(avail, 64U);
				int sent = uart_fifo_fill(dev, data, (int)to_send);

				if (sent > 0) {
					ring_buf_consume(&usb_to_uart_ring, (uint32_t)sent);
				} else {
					break;
				}
			}
		}
	}
}

static void cdc_uart_isr_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (true) {
		uart_irq_update(dev);
		if (uart_irq_is_pending(dev) <= 0) {
			break;
		}

		if (uart_irq_rx_ready(dev) > 0) {
			uint8_t chunk[USB_ISR_CHUNK_SIZE];
			bool active = (atomic_get(&usb_connected) != 0);
			bool pushed = false;
			int rd;

			while ((rd = uart_fifo_read(dev, chunk, sizeof(chunk))) > 0) {
				if (!active) {
					continue;
				}

				uint32_t written = ring_buf_put(&usb_to_uart_ring, chunk,
								(uint32_t)rd);

				if (written > 0U) {
					pushed = true;
				}
				if (written < (uint32_t)rd) {
					atomic_add(&usb_rx_dropped,
						   (atomic_val_t)(rd - (int)written));
				}
			}

			if (pushed) {
				uart_irq_tx_enable(uart_dev);
			}
		}

		if (uart_irq_tx_ready(dev) > 0) {
			if (atomic_get(&usb_connected) == 0) {
				uart_irq_tx_disable(dev);
				continue;
			}

			uint8_t *data;
			uint32_t avail = ring_buf_get_ptr(&uart_to_usb_ring, &data, 0U);

			if (avail == 0U) {
				uart_irq_tx_disable(dev);
			} else {
				uint32_t to_send = MIN(avail, 256U);
				int sent = uart_fifo_fill(dev, data, (int)to_send);

				if (sent > 0) {
					ring_buf_consume(&uart_to_usb_ring, (uint32_t)sent);
				} else {
					break;
				}
			}
		}
	}
}

static void on_uart_conn_change(bool connected)
{
	if (connected) {
		uart_irq_rx_disable(uart_dev);
		uart_irq_tx_disable(uart_dev);
		uart_irq_tx_disable(cdc_dev);

		ring_buf_reset(&uart_to_usb_ring);
		ring_buf_reset(&usb_to_uart_ring);
		atomic_set(&uart_rx_dropped, 0);
		atomic_set(&uart_rx_overruns, 0);
		atomic_set(&usb_rx_dropped, 0);

		atomic_set(&usb_connected, 1);
		uart_irq_rx_enable(uart_dev);
		uart_irq_rx_enable(cdc_dev);
	} else {
		atomic_set(&usb_connected, 0);
		uart_irq_tx_disable(cdc_dev);

#if defined(CONFIG_LOG)
		long u_drop = (long)atomic_get(&uart_rx_dropped);
		long u_ovr = (long)atomic_get(&uart_rx_overruns);
		long h_drop = (long)atomic_get(&usb_rx_dropped);

		if (u_drop > 0L) {
			LOG_WRN("USART1 session ended with %ld UART RX bytes dropped", u_drop);
		}
		if (u_ovr > 0L) {
			LOG_WRN("USART1 session ended with %ld UART RX hardware overrun(s)", u_ovr);
		}
		if (h_drop > 0L) {
			LOG_WRN("USART1 session ended with %ld USB->UART bytes dropped", h_drop);
		}
#endif
	}
}

int uart_usb_gate_start(void)
{
	int err;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("Bridge physical UART device is not ready");
		return -ENODEV;
	}

	if (!device_is_ready(cdc_dev)) {
		LOG_ERR("Virtual UART 2 (USART1 CDC-ACM) is not ready");
		return -ENODEV;
	}

	err = uart_irq_callback_user_data_set(uart_dev, uart_isr_cb, NULL);
	if (err < 0) {
		LOG_ERR("Failed to register physical UART IRQ callback (%d)", err);
		return err;
	}

	err = uart_irq_callback_user_data_set(cdc_dev, cdc_uart_isr_cb, NULL);
	if (err < 0) {
		LOG_ERR("Failed to register USART1 CDC-ACM callback (%d)", err);
		return err;
	}

	uart_irq_tx_disable(uart_dev);
	uart_irq_rx_enable(uart_dev);

	uart_irq_tx_disable(cdc_dev);
	uart_irq_rx_enable(cdc_dev);

	usb_cdc_register_port(USB_CDC_PORT_UART, cdc_dev,
			      on_uart_conn_change, on_uart_line_coding);

	return 0;
}

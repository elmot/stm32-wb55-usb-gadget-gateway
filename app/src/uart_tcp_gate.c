/*
 * Bidirectional interrupt-driven UART <-> TCP bridge on CONFIG_APP_TCP_PORT
 */

#include "uart_tcp_gate.h"
#include "status_led.h"
#include "tcp_server.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(uart_tcp_gate, LOG_LEVEL_INF);

#define UART_GATE_NODE DT_ALIAS(uart_gate)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(UART_GATE_NODE),
	     "Devicetree alias 'uart-gate' must point to an enabled UART");

#define TCP_SERVER_STACK_SIZE  3072
#define UART_TO_TCP_STACK_SIZE 2048

#define TCP_RX_CHUNK_SIZE      256
#define TCP_TX_CHUNK_SIZE      256
#define UART_ISR_CHUNK_SIZE    32

static const struct device *const uart_dev = DEVICE_DT_GET(UART_GATE_NODE);

RING_BUF_DECLARE(uart_rx_ring, CONFIG_APP_UART_RX_RING_BUF_SIZE);
RING_BUF_DECLARE(uart_tx_ring, CONFIG_APP_UART_TX_RING_BUF_SIZE);

static K_SEM_DEFINE(uart_rx_sem, 0, 1);
static K_SEM_DEFINE(uart_tx_space_sem, 0, 1);
static K_SEM_DEFINE(client_connected_sem, 0, 1);
static K_SEM_DEFINE(uart_to_tcp_done_sem, 0, 1);

static atomic_t client_active = ATOMIC_INIT(0);
static atomic_t session_closing = ATOMIC_INIT(0);
static atomic_t uart_rx_dropped = ATOMIC_INIT(0);
static atomic_t uart_rx_overruns = ATOMIC_INIT(0);
static int active_client_sock = -1;

static K_THREAD_STACK_DEFINE(tcp_server_stack, TCP_SERVER_STACK_SIZE);
static K_THREAD_STACK_DEFINE(uart_to_tcp_stack, UART_TO_TCP_STACK_SIZE);
static struct k_thread tcp_server_thread;
static struct k_thread uart_to_tcp_thread;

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
			bool active = atomic_get(&client_active) != 0;
			bool pushed = false;
			int rd;

			while ((rd = uart_fifo_read(dev, chunk, sizeof(chunk))) > 0) {
				if (!active) {
					continue;
				}

				uint32_t written = ring_buf_put(&uart_rx_ring, chunk, (uint32_t)rd);

				if (written > 0U) {
					pushed = true;
				}
				if (written < (uint32_t)rd) {
					atomic_add(&uart_rx_dropped,
						   (atomic_val_t)(rd - (int)written));
				}
			}

			if (pushed) {
				k_sem_give(&uart_rx_sem);
			}
		}

		if (uart_irq_tx_ready(dev) > 0) {
			uint8_t *data;
			uint32_t avail = ring_buf_get_ptr(&uart_tx_ring, &data, 0U);

			if (avail == 0U) {
				uart_irq_tx_disable(dev);
			} else {
				uint32_t to_send = MIN(avail, 64U);
				int sent = uart_fifo_fill(dev, data, (int)to_send);

				if (sent > 0) {
					ring_buf_consume(&uart_tx_ring, (uint32_t)sent);
					k_sem_give(&uart_tx_space_sem);
				}
			}
		}
	}
}

static int uart_tx_write_all(const uint8_t *buf, size_t len)
{
	size_t offset = 0;

	while (offset < len) {
		if (atomic_get(&session_closing) != 0) {
			return -EPIPE;
		}

		uint32_t written = ring_buf_put(&uart_tx_ring, buf + offset,
						(uint32_t)(len - offset));
		if (written > 0U) {
			offset += written;
			uart_irq_tx_enable(uart_dev);
		} else {
			uart_irq_tx_enable(uart_dev);
			(void)k_sem_take(&uart_tx_space_sem, K_MSEC(50));
		}
	}

	return 0;
}

static void uart_to_tcp_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static uint8_t tx_buf[TCP_TX_CHUNK_SIZE];

	while (true) {
		k_sem_take(&client_connected_sem, K_FOREVER);

		int sock = active_client_sock;

		while (atomic_get(&session_closing) == 0) {
			uint32_t n = ring_buf_get(&uart_rx_ring, tx_buf, sizeof(tx_buf));

			if (n == 0U) {
				(void)k_sem_take(&uart_rx_sem, K_MSEC(200));
				continue;
			}

			int err = tcp_send_all(sock, tx_buf, n, &session_closing);

			if (err < 0) {
				LOG_WRN("TCP send failed (%d); closing session", err);
				atomic_set(&session_closing, 1);
				(void)zsock_shutdown(sock, ZSOCK_SHUT_RD);
				break;
			}

			status_led_activity();
		}

		k_sem_give(&uart_to_tcp_done_sem);
	}
}

static void handle_client_session(int client_sock)
{
	static uint8_t rx_buf[TCP_RX_CHUNK_SIZE];

	/* Discard stale RX bytes and any unsent TX bytes from a prior session. */
	uart_irq_rx_disable(uart_dev);
	uart_irq_tx_disable(uart_dev);
	ring_buf_reset(&uart_rx_ring);
	ring_buf_reset(&uart_tx_ring);
	atomic_set(&uart_rx_dropped, 0);
	atomic_set(&uart_rx_overruns, 0);
	k_sem_reset(&uart_rx_sem);
	k_sem_reset(&uart_tx_space_sem);
	k_sem_reset(&uart_to_tcp_done_sem);

	active_client_sock = client_sock;
	atomic_set(&session_closing, 0);
	atomic_set(&client_active, 1);
	uart_irq_rx_enable(uart_dev);

	status_led_service_set_connected(STATUS_LED_SVC_UART, true);
	k_sem_give(&client_connected_sem);

	while (atomic_get(&session_closing) == 0) {
		ssize_t n = zsock_recv(client_sock, rx_buf, sizeof(rx_buf), 0);

		if (n == 0) {
			LOG_INF("TCP client disconnected");
			break;
		}

		if (n < 0) {
			if (errno == EINTR || errno == EAGAIN) {
				continue;
			}
			LOG_WRN("TCP recv error (%d)", errno);
			break;
		}

		status_led_activity();

		if (uart_tx_write_all(rx_buf, (size_t)n) < 0) {
			break;
		}
	}

	atomic_set(&client_active, 0);
	atomic_set(&session_closing, 1);
	(void)zsock_shutdown(client_sock, ZSOCK_SHUT_RD);
	k_sem_give(&uart_rx_sem);

	/* Ensure the UART->TCP thread has exited before tcp_server closes the socket. */
	k_sem_take(&uart_to_tcp_done_sem, K_FOREVER);

	active_client_sock = -1;
	status_led_service_set_connected(STATUS_LED_SVC_UART, false);

#if defined(CONFIG_LOG)
	long dropped = (long)atomic_get(&uart_rx_dropped);
	long overruns = (long)atomic_get(&uart_rx_overruns);

	if (dropped > 0L) {
		LOG_WRN("Session ended with %ld UART RX bytes dropped", dropped);
	}
	if (overruns > 0L) {
		LOG_WRN("Session ended with %ld UART RX hardware overrun(s)", overruns);
	}
#endif
}

static void tcp_server_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	tcp_server_run(CONFIG_APP_TCP_PORT, "UART<->TCP gate", handle_client_session);
}

int uart_tcp_gate_start(void)
{
	int err;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("Bridge UART device is not ready");
		return -ENODEV;
	}

	err = uart_irq_callback_user_data_set(uart_dev, uart_isr_cb, NULL);
	if (err < 0) {
		LOG_ERR("Failed to register UART IRQ callback (%d)", err);
		return err;
	}

	uart_irq_tx_disable(uart_dev);
	uart_irq_rx_enable(uart_dev);

	k_thread_create(&uart_to_tcp_thread, uart_to_tcp_stack,
			K_THREAD_STACK_SIZEOF(uart_to_tcp_stack),
			uart_to_tcp_entry, NULL, NULL, NULL,
			GATE_BRIDGE_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&uart_to_tcp_thread, "uart_to_tcp");

	k_thread_create(&tcp_server_thread, tcp_server_stack,
			K_THREAD_STACK_SIZEOF(tcp_server_stack),
			tcp_server_entry, NULL, NULL, NULL,
			GATE_BRIDGE_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&tcp_server_thread, "tcp_uart_gate");

	return 0;
}

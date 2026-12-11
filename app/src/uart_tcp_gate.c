/*
 * Bidirectional interrupt-driven UART <-> TCP bridge on CONFIG_APP_TCP_PORT
 */

#include "uart_tcp_gate.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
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
#define GATE_THREAD_PRIORITY   K_PRIO_PREEMPT(7)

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
static int active_client_sock = -1;

static K_THREAD_STACK_DEFINE(tcp_server_stack, TCP_SERVER_STACK_SIZE);
static K_THREAD_STACK_DEFINE(uart_to_tcp_stack, UART_TO_TCP_STACK_SIZE);
static struct k_thread tcp_server_thread;
static struct k_thread uart_to_tcp_thread;

#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led0))
static const struct gpio_dt_spec idle_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool idle_led_ready;

static void client_led_init(void)
{
	/* Blue LED stays ON whenever no TCP client is connected. */
	if (gpio_is_ready_dt(&idle_led) &&
	    gpio_pin_configure_dt(&idle_led, GPIO_OUTPUT_ACTIVE) == 0) {
		idle_led_ready = true;
	}
}

static void client_led_set(bool connected)
{
	if (idle_led_ready) {
		(void)gpio_pin_set_dt(&idle_led, connected ? 0 : 1);
	}
}
#else
static inline void client_led_init(void) {}
static inline void client_led_set(bool connected) { ARG_UNUSED(connected); }
#endif

#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led1))
#define TRAFFIC_LED_HALF_PERIOD K_MSEC(50)

static const struct gpio_dt_spec traffic_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static bool traffic_led_ready;
static bool traffic_led_on;
static atomic_t traffic_seen = ATOMIC_INIT(0);

static void traffic_led_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(traffic_led_work, traffic_led_work_handler);

static void traffic_led_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!traffic_led_ready) {
		return;
	}

	if (traffic_led_on) {
		traffic_led_on = false;
		(void)gpio_pin_set_dt(&traffic_led, 0);
		if (atomic_get(&traffic_seen) != 0) {
			(void)k_work_schedule(&traffic_led_work, TRAFFIC_LED_HALF_PERIOD);
		}
	} else if (atomic_cas(&traffic_seen, 1, 0)) {
		traffic_led_on = true;
		(void)gpio_pin_set_dt(&traffic_led, 1);
		(void)k_work_schedule(&traffic_led_work, TRAFFIC_LED_HALF_PERIOD);
	}
}

static void traffic_led_init(void)
{
	if (gpio_is_ready_dt(&traffic_led) &&
	    gpio_pin_configure_dt(&traffic_led, GPIO_OUTPUT_INACTIVE) == 0) {
		traffic_led_ready = true;
	}
}

static void traffic_led_pulse(void)
{
	if (!traffic_led_ready) {
		return;
	}

	atomic_set(&traffic_seen, 1);
	(void)k_work_schedule(&traffic_led_work, K_NO_WAIT);
}
#else
static inline void traffic_led_init(void) {}
static inline void traffic_led_pulse(void) {}
#endif

static void uart_isr_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (true) {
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

static int tcp_send_all(int sock, const uint8_t *buf, size_t len)
{
	size_t offset = 0;

	while (offset < len) {
		if (atomic_get(&session_closing) != 0) {
			return -EPIPE;
		}

		ssize_t sent = zsock_send(sock, buf + offset, len - offset, 0);

		if (sent < 0) {
			if (errno == EINTR || errno == EAGAIN) {
				k_msleep(5);
				continue;
			}
			return -errno;
		}

		if (sent == 0) {
			return -ECONNRESET;
		}

		offset += (size_t)sent;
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

			int err = tcp_send_all(sock, tx_buf, n);

			if (err < 0) {
				LOG_WRN("TCP send failed (%d); closing session", err);
				atomic_set(&session_closing, 1);
				(void)zsock_shutdown(sock, ZSOCK_SHUT_RDWR);
				break;
			}

			traffic_led_pulse();
		}

		k_sem_give(&uart_to_tcp_done_sem);
	}
}

static int create_listen_socket(void)
{
	int sock;
	int opt = 1;
	struct net_sockaddr_in bind_addr;

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		LOG_ERR("Failed to create TCP socket (%d)", errno);
		return -errno;
	}

	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR,
			       &opt, sizeof(opt));

	memset(&bind_addr, 0, sizeof(bind_addr));
	bind_addr.sin_family = NET_AF_INET;
	bind_addr.sin_addr.s_addr = net_htonl(NET_INADDR_ANY);
	bind_addr.sin_port = net_htons(CONFIG_APP_TCP_PORT);

	if (zsock_bind(sock, (struct net_sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		int err = -errno;

		LOG_ERR("Failed to bind TCP port %d (%d)", CONFIG_APP_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	if (zsock_listen(sock, 1) < 0) {
		int err = -errno;

		LOG_ERR("Failed to listen on TCP port %d (%d)", CONFIG_APP_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	return sock;
}

static void handle_client_session(int client_sock)
{
	static uint8_t rx_buf[TCP_RX_CHUNK_SIZE];
	int nodelay = 1;

	(void)zsock_setsockopt(client_sock, NET_IPPROTO_TCP, ZSOCK_TCP_NODELAY,
			       &nodelay, sizeof(nodelay));

	/* Discard any stale RX bytes captured before this client connected. */
	uart_irq_rx_disable(uart_dev);
	ring_buf_reset(&uart_rx_ring);
	atomic_set(&uart_rx_dropped, 0);
	k_sem_reset(&uart_rx_sem);
	k_sem_reset(&uart_to_tcp_done_sem);

	active_client_sock = client_sock;
	atomic_set(&session_closing, 0);
	atomic_set(&client_active, 1);
	uart_irq_rx_enable(uart_dev);

	client_led_set(true);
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

		traffic_led_pulse();

		if (uart_tx_write_all(rx_buf, (size_t)n) < 0) {
			break;
		}
	}

	atomic_set(&client_active, 0);
	atomic_set(&session_closing, 1);
	(void)zsock_shutdown(client_sock, ZSOCK_SHUT_RDWR);
	k_sem_give(&uart_rx_sem);

	/* Ensure the UART->TCP thread has exited before closing the descriptor. */
	k_sem_take(&uart_to_tcp_done_sem, K_FOREVER);

	(void)zsock_close(client_sock);
	active_client_sock = -1;
	client_led_set(false);

#if defined(CONFIG_LOG)
	long dropped = (long)atomic_get(&uart_rx_dropped);

	if (dropped > 0L) {
		LOG_WRN("Session ended with %ld UART RX bytes dropped", dropped);
	}
#endif
}

static void tcp_server_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int listen_sock = -1;

	while (listen_sock < 0) {
		listen_sock = create_listen_socket();
		if (listen_sock < 0) {
			k_msleep(500);
		}
	}

	LOG_INF("UART<->TCP gate listening on port %d", CONFIG_APP_TCP_PORT);

	while (true) {
		struct net_sockaddr_in peer_addr;
		net_socklen_t peer_len = sizeof(peer_addr);

		int client_sock = zsock_accept(listen_sock,
					       (struct net_sockaddr *)&peer_addr,
					       &peer_len);
		if (client_sock < 0) {
			LOG_ERR("accept() failed (%d)", errno);
			k_msleep(100);
			continue;
		}

#if defined(CONFIG_LOG)
		char peer_str[NET_IPV4_ADDR_LEN];

		LOG_INF("Accepted TCP client %s:%u",
			net_addr_ntop(NET_AF_INET, &peer_addr.sin_addr,
				      peer_str, sizeof(peer_str)),
			net_ntohs(peer_addr.sin_port));
#endif

		handle_client_session(client_sock);
	}
}

int uart_tcp_gate_start(void)
{
	int err;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("Bridge UART device is not ready");
		return -ENODEV;
	}

	client_led_init();
	traffic_led_init();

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
			GATE_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&uart_to_tcp_thread, "uart_to_tcp");

	k_thread_create(&tcp_server_thread, tcp_server_stack,
			K_THREAD_STACK_SIZEOF(tcp_server_stack),
			tcp_server_entry, NULL, NULL, NULL,
			GATE_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&tcp_server_thread, "tcp_uart_gate");

	return 0;
}

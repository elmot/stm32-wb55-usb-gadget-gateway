/*
 * Shared single-client TCP server helper with keepalive and socket timeouts.
 */

#include "tcp_server.h"

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <zephyr/logging/log.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/socket.h>

LOG_MODULE_REGISTER(tcp_server, LOG_LEVEL_INF);

#define TCP_CLIENT_RCV_TIMEOUT_US (500 * USEC_PER_MSEC)
#define TCP_CLIENT_SND_TIMEOUT_S  1

/* Listen-socket setup retry backoff (doubles from MIN up to MAX). */
#define TCP_LISTEN_RETRY_MIN_MS   500
#define TCP_LISTEN_RETRY_MAX_MS   10000

static int listen_socket_open(uint16_t port, const char *name, bool log_errors)
{
	int sock;
	int opt = 1;
	struct net_sockaddr_in bind_addr;

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		int err = -errno;

		if (log_errors) {
			LOG_ERR("%s: failed to create TCP socket (%d)", name, -err);
		}
		return err;
	}

	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR,
			       &opt, sizeof(opt));

	memset(&bind_addr, 0, sizeof(bind_addr));
	bind_addr.sin_family = NET_AF_INET;
	bind_addr.sin_addr.s_addr = net_htonl(NET_INADDR_ANY);
	bind_addr.sin_port = net_htons(port);

	if (zsock_bind(sock, (struct net_sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		int err = -errno;

		if (log_errors) {
			LOG_ERR("%s: failed to bind TCP port %u (%d)", name, port, -err);
		}
		(void)zsock_close(sock);
		return err;
	}

	if (zsock_listen(sock, 1) < 0) {
		int err = -errno;

		if (log_errors) {
			LOG_ERR("%s: failed to listen on TCP port %u (%d)", name, port, -err);
		}
		(void)zsock_close(sock);
		return err;
	}

	return sock;
}

int tcp_server_listen(uint16_t port, const char *name)
{
	return listen_socket_open(port, name, true);
}

static void set_sockopt_int(int sock, int level, int optname, int val, const char *label)
{
	if (zsock_setsockopt(sock, level, optname, &val, sizeof(val)) < 0) {
		LOG_WRN("setsockopt(%s) failed (%d)", label, errno);
	}
}

void tcp_client_sock_configure(int sock)
{
	struct zsock_timeval rcv_tv = {
		.tv_sec = 0,
		.tv_usec = TCP_CLIENT_RCV_TIMEOUT_US,
	};
	struct zsock_timeval snd_tv = {
		.tv_sec = TCP_CLIENT_SND_TIMEOUT_S,
		.tv_usec = 0,
	};

	set_sockopt_int(sock, NET_IPPROTO_TCP, ZSOCK_TCP_NODELAY, 1, "TCP_NODELAY");
	set_sockopt_int(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_KEEPALIVE, 1, "SO_KEEPALIVE");
	set_sockopt_int(sock, NET_IPPROTO_TCP, ZSOCK_TCP_KEEPIDLE,
			CONFIG_APP_TCP_KEEPALIVE_IDLE_SEC, "TCP_KEEPIDLE");
	set_sockopt_int(sock, NET_IPPROTO_TCP, ZSOCK_TCP_KEEPINTVL,
			CONFIG_APP_TCP_KEEPALIVE_INTVL_SEC, "TCP_KEEPINTVL");
	set_sockopt_int(sock, NET_IPPROTO_TCP, ZSOCK_TCP_KEEPCNT,
			CONFIG_APP_TCP_KEEPALIVE_CNT, "TCP_KEEPCNT");

	if (zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_RCVTIMEO,
			     &rcv_tv, sizeof(rcv_tv)) < 0) {
		LOG_WRN("setsockopt(SO_RCVTIMEO) failed (%d)", errno);
	}
	if (zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO,
			     &snd_tv, sizeof(snd_tv)) < 0) {
		LOG_WRN("setsockopt(SO_SNDTIMEO) failed (%d)", errno);
	}
}

int tcp_send_all(int sock, const void *buf, size_t len, const atomic_t *abort)
{
	const uint8_t *bytes = (const uint8_t *)buf;
	size_t offset = 0U;

	while (offset < len) {
		if (abort != NULL && atomic_get(abort) != 0) {
			return -EPIPE;
		}

		ssize_t sent = zsock_send(sock, bytes + offset, len - offset, 0);

		if (sent < 0) {
			if (errno == EINTR) {
				continue;
			}
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				if (abort == NULL) {
					return -EAGAIN;
				}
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

FUNC_NORETURN void tcp_server_run(uint16_t port, const char *name,
				  tcp_session_handler_t handler)
{
	int listen_sock = -1;
	int last_err = 0;
	uint32_t attempts = 0U;
	int32_t retry_ms = TCP_LISTEN_RETRY_MIN_MS;

	while (listen_sock < 0) {
		/*
		 * Log the first failure and any change of error code; repeated
		 * identical failures are retried silently with exponential backoff.
		 */
		listen_sock = listen_socket_open(port, name, attempts == 0U);
		attempts++;
		if (listen_sock >= 0) {
			break;
		}

		if (attempts > 1U && listen_sock != last_err) {
			LOG_ERR("%s: TCP port %u setup still failing (%d), attempt %u",
				name, port, listen_sock, attempts);
		}
		last_err = listen_sock;

		k_msleep(retry_ms);
		retry_ms = MIN(retry_ms * 2, TCP_LISTEN_RETRY_MAX_MS);
	}

	if (attempts > 1U) {
		LOG_INF("%s: TCP port %u setup succeeded after %u attempts",
			name, port, attempts);
	}

	LOG_INF("%s listening on port %u", name, port);

	while (true) {
		struct net_sockaddr_in peer_addr;
		net_socklen_t peer_len = sizeof(peer_addr);

		int client_sock = zsock_accept(listen_sock,
					       (struct net_sockaddr *)&peer_addr,
					       &peer_len);
		if (client_sock < 0) {
			LOG_ERR("%s accept() failed (%d)", name, errno);
			k_msleep(100);
			continue;
		}

#if defined(CONFIG_LOG)
		char peer_str[NET_IPV4_ADDR_LEN];

		LOG_INF("%s accepted TCP client %s:%u", name,
			net_addr_ntop(NET_AF_INET, &peer_addr.sin_addr,
				      peer_str, sizeof(peer_str)),
			net_ntohs(peer_addr.sin_port));
#endif

		tcp_client_sock_configure(client_sock);
		handler(client_sock);
		(void)zsock_close(client_sock);
	}
}

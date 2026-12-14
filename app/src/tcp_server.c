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

int tcp_server_listen(uint16_t port, const char *name)
{
	int sock;
	int opt = 1;
	struct net_sockaddr_in bind_addr;

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		LOG_ERR("%s: failed to create TCP socket (%d)", name, errno);
		return -errno;
	}

	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR,
			       &opt, sizeof(opt));

	memset(&bind_addr, 0, sizeof(bind_addr));
	bind_addr.sin_family = NET_AF_INET;
	bind_addr.sin_addr.s_addr = net_htonl(NET_INADDR_ANY);
	bind_addr.sin_port = net_htons(port);

	if (zsock_bind(sock, (struct net_sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		int err = -errno;

		LOG_ERR("%s: failed to bind TCP port %u (%d)", name, port, -err);
		(void)zsock_close(sock);
		return err;
	}

	if (zsock_listen(sock, 1) < 0) {
		int err = -errno;

		LOG_ERR("%s: failed to listen on TCP port %u (%d)", name, port, -err);
		(void)zsock_close(sock);
		return err;
	}

	return sock;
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

	while (listen_sock < 0) {
		listen_sock = tcp_server_listen(port, name);
		if (listen_sock < 0) {
			k_msleep(500);
		}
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

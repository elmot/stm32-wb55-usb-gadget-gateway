/*
 * Shared single-client TCP server helper with keepalive and socket timeouts.
 */

#ifndef APP_TCP_SERVER_H_
#define APP_TCP_SERVER_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/* Bridges (UART 4501, Thread RCP 4502) outrank ToF (4503); lower number = higher priority */
#define GATE_BRIDGE_THREAD_PRIORITY K_PRIO_PREEMPT(7)
#define GATE_TOF_THREAD_PRIORITY    K_PRIO_PREEMPT(8)

typedef void (*tcp_session_handler_t)(int client_sock);

/**
 * Create, bind (INADDR_ANY), and listen (backlog 1) on a TCP port.
 *
 * @return Listening socket descriptor on success, or negative errno on failure.
 */
int tcp_server_listen(uint16_t port, const char *name);

/**
 * Apply standard gateway socket options (TCP_NODELAY, TCP keepalive,
 * SO_RCVTIMEO, SO_SNDTIMEO) to an accepted client socket.
 */
void tcp_client_sock_configure(int sock);

/**
 * Send all bytes in @p buf over @p sock.
 *
 * Checks @p abort (if non-NULL) before each send and across send-timeout
 * retries so teardown never hangs on a stalled peer.
 *
 * @return 0 on success, -EPIPE if aborted, -EAGAIN on send timeout when
 *         @p abort is NULL, -ECONNRESET on peer close, or negative errno.
 */
int tcp_send_all(int sock, const void *buf, size_t len, const atomic_t *abort);

/**
 * Run a blocking single-client TCP accept loop for @p handler.
 *
 * Retries listen-socket setup with exponential backoff (500 ms .. 10 s),
 * logging only the first failure and subsequent error-code changes.
 * Configures each accepted client socket, invokes @p handler(client_sock),
 * and closes @p client_sock when @p handler returns.
 */
FUNC_NORETURN void tcp_server_run(uint16_t port, const char *name,
				  tcp_session_handler_t handler);

#endif /* APP_TCP_SERVER_H_ */

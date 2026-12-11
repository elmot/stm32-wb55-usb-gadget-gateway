/*
 * Bidirectional UART <-> TCP bridge on CONFIG_APP_TCP_PORT (default 4501)
 */

#ifndef STM32WB55_GATEWAY_UART_TCP_GATE_H
#define STM32WB55_GATEWAY_UART_TCP_GATE_H

/**
 * Initialize the bridge UART and start the TCP server on CONFIG_APP_TCP_PORT.
 *
 * @return 0 on success, negative errno on failure.
 */
int uart_tcp_gate_start(void);

#endif /* STM32WB55_GATEWAY_UART_TCP_GATE_H */

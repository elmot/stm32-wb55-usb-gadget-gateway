/*
 * STM32WB55 Cortex-M4 USB CDC-NCM Ethernet + UART<->TCP Gateway (port 4501)
 */

#include "uart_tcp_gate.h"
#include "usb_net.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	int err;

	LOG_INF("Starting STM32WB55 USB-Ethernet UART<->TCP gateway");

	err = usb_net_init();
	if (err != 0) {
		LOG_ERR("USB network initialization failed (%d)", err);
		return err;
	}

	err = uart_tcp_gate_start();
	if (err != 0) {
		LOG_ERR("UART<->TCP gate startup failed (%d)", err);
		return err;
	}

	return 0;
}

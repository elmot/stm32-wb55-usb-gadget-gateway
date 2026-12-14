/*
 * STM32WB55 Cortex-M4 Gateway:
 *   - USB CDC-NCM Ethernet + DHCPv4 (or static IPv4)
 *   - USART1 <-> TCP bridge (port 4501)
 *   - Cortex-M0+ Thread RCP <-> TCP gateway (port 4502)
 *   - X-NUCLEO-53L1A1 VL53L1X ToF -> NDJSON TCP streamer (port 4503)
 *   - Status LEDs (network, service connectivity, bridge inactivity)
 */

#include "status_led.h"
#include "uart_tcp_gate.h"
#include "usb_net.h"

#if defined(CONFIG_APP_THREAD_RCP_GATE)
#include "thread_rcp_gate.h"
#endif

#if defined(CONFIG_APP_TOF_TCP_GATE)
#include "tof_tcp_gate.h"
#endif

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	int err;

	LOG_INF("Starting STM32WB55 USB-Ethernet UART + Thread RCP + ToF gateway");

	status_led_init();

	/* Start all services independently; failures are logged without halting peers. */
	err = usb_net_init();
	if (err != 0) {
		LOG_ERR("USB network initialization failed (%d)", err);
	}

	err = uart_tcp_gate_start();
	if (err != 0) {
		LOG_ERR("UART<->TCP gate startup failed (%d)", err);
	}

#if defined(CONFIG_APP_THREAD_RCP_GATE)
	err = thread_rcp_gate_start();
	if (err != 0) {
		LOG_ERR("Thread RCP<->TCP gate startup failed (%d)", err);
	}
#endif

#if defined(CONFIG_APP_TOF_TCP_GATE)
	err = tof_tcp_gate_start();
	if (err != 0) {
		LOG_ERR("VL53L1X ToF<->TCP gate startup failed (%d)", err);
	}
#endif

	return 0;
}

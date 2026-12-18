/*
 * STM32WB55 Cortex-M4 Multi-CDC-ACM USB Gateway:
 *   - Virtual UART 1 (ttyACM0): Cortex-M0+ Thread RCP Spinel HDLC gateway
 *   - Virtual UART 2 (ttyACM1): USB <-> physical USART1 bridge (dynamic baud)
 *   - Virtual UART 3 (ttyACM2): X-NUCLEO-53L1A1 VL53L1X ToF NDJSON streamer
 *   - Status LEDs:
 *       * Blue  (LD1): ON when Virtual UART 1 is not connected
 *       * Green (LD2): ON when Virtual UART 3 is not connected
 *       * Red   (LD3): ON after 10 minutes with no Virtual UART 1 traffic
 */

#include "status_led.h"
#include "uart_usb_gate.h"
#include "usb_cdc.h"

#if defined(CONFIG_APP_THREAD_RCP_GATE)
#include "thread_rcp_gate.h"
#endif

#if defined(CONFIG_APP_TOF_GATE)
#include "tof_usb_gate.h"
#endif

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	int err;

	LOG_INF("Starting STM32WB55 3x USB CDC-ACM gateway (Thread RCP + USART1 + ToF)");

	status_led_init();

	/*
	 * Start all 3 virtual UART services independently before enabling USB
	 * so every port's callbacks are registered before host enumeration.
	 */
#if defined(CONFIG_APP_THREAD_RCP_GATE)
	err = thread_rcp_gate_start();
	if (err != 0) {
		LOG_ERR("Thread RCP gateway startup failed (%d)", err);
	}
#endif

	err = uart_usb_gate_start();
	if (err != 0) {
		LOG_ERR("USB<->USART1 gateway startup failed (%d)", err);
	}

#if defined(CONFIG_APP_TOF_GATE)
	err = tof_usb_gate_start();
	if (err != 0) {
		LOG_ERR("VL53L1X ToF gateway startup failed (%d)", err);
	}
#endif

	err = usb_cdc_init();
	if (err != 0) {
		LOG_ERR("USB CDC-ACM initialization failed (%d)", err);
	}

	return 0;
}

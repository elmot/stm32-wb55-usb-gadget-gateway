/*
 * Board status LEDs (all-OFF = healthy):
 *
 * - led1 (green, LD2): ON when USB Ethernet is down or has no IPv4 address.
 * - led0 (blue,  LD1): ON when any enabled gateway service has no TCP client.
 * - led2 (red,   LD3): ON when no UART or Thread RCP bridge data activity has
 *   occurred for the configured inactivity timeout (default 10 minutes). ToF
 *   streaming is intentionally excluded from activity tracking.
 */

#ifndef APP_STATUS_LED_H_
#define APP_STATUS_LED_H_

#include <stdbool.h>
#include <zephyr/sys/util.h>

enum status_led_service {
	STATUS_LED_SVC_UART = BIT(0),
	STATUS_LED_SVC_THREAD_RCP = BIT(1),
	STATUS_LED_SVC_TOF = BIT(2),
};

void status_led_init(void);
void status_led_net_set_ready(bool ready);
void status_led_service_set_connected(enum status_led_service svc, bool connected);
void status_led_activity(void);

#endif /* APP_STATUS_LED_H_ */

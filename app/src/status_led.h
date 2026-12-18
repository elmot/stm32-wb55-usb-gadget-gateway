/*
 * Board status LEDs (all-OFF = healthy):
 *
 * - led0 (blue,  LD1): ON when Virtual UART 1 (Thread RCP) is not connected.
 * - led1 (green, LD2): ON when Virtual UART 3 (ToF sensor) is not connected.
 * - led2 (red,   LD3): ON when no traffic has occurred on Virtual UART 1
 *   (Thread RCP) for CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC seconds
 *   (default 600 s / 10 min).
 */

#ifndef APP_STATUS_LED_H_
#define APP_STATUS_LED_H_

#include <stdbool.h>

void status_led_init(void);
void status_led_uart1_set_connected(bool connected);
void status_led_uart3_set_connected(bool connected);
void status_led_uart1_activity(void);

#endif /* APP_STATUS_LED_H_ */

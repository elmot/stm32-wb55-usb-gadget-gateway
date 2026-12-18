/*
 * Board status LEDs (all-OFF = healthy):
 *
 * - led0 (blue,  LD1): ON when Virtual UART 1 (Thread RCP) is not connected.
 * - led1 (green, LD2): ON when Virtual UART 3 (ToF sensor) is not connected.
 * - led2 (red,   LD3): ON when no traffic has occurred on Virtual UART 1
 *   (Thread RCP) for CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC seconds
 *   (default 600 s / 10 min).
 */

#include "status_led.h"

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

/* -------------------------------------------------------------------------
 * Blue LED (led0 / LD1): ON when Virtual UART 1 (Thread RCP) is disconnected
 * ------------------------------------------------------------------------- */
#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led0))
static const struct gpio_dt_spec uart1_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool uart1_led_ready;

static void uart1_led_init(void)
{
	/* Start ON until Virtual UART 1 is connected. */
	if (gpio_is_ready_dt(&uart1_led) &&
	    gpio_pin_configure_dt(&uart1_led, GPIO_OUTPUT_ACTIVE) == 0) {
		uart1_led_ready = true;
	}
}

void status_led_uart1_set_connected(bool connected)
{
	if (uart1_led_ready) {
		(void)gpio_pin_set_dt(&uart1_led, connected ? 0 : 1);
	}
}
#else
static inline void uart1_led_init(void) {}
void status_led_uart1_set_connected(bool connected) { ARG_UNUSED(connected); }
#endif

/* -------------------------------------------------------------------------
 * Green LED (led1 / LD2): ON when Virtual UART 3 (ToF sensor) is disconnected
 * ------------------------------------------------------------------------- */
#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led1))
static const struct gpio_dt_spec uart3_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static bool uart3_led_ready;

static void uart3_led_init(void)
{
	/* Start ON until Virtual UART 3 is connected. */
	if (gpio_is_ready_dt(&uart3_led) &&
	    gpio_pin_configure_dt(&uart3_led, GPIO_OUTPUT_ACTIVE) == 0) {
		uart3_led_ready = true;
	}
}

void status_led_uart3_set_connected(bool connected)
{
	if (uart3_led_ready) {
		(void)gpio_pin_set_dt(&uart3_led, connected ? 0 : 1);
	}
}
#else
static inline void uart3_led_init(void) {}
void status_led_uart3_set_connected(bool connected) { ARG_UNUSED(connected); }
#endif

/* -------------------------------------------------------------------------
 * Red LED (led2 / LD3): ON after 10 minutes with no Virtual UART 1 traffic
 * ------------------------------------------------------------------------- */
#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led2))
#define INACTIVITY_TIMEOUT_MS \
	((int64_t)CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC * MSEC_PER_SEC)

static const struct gpio_dt_spec inactivity_led = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static bool inactivity_led_ready;
static bool inactivity_led_on;
static int64_t last_activity_ms;
static struct k_spinlock inactivity_lock;

static void inactivity_led_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(inactivity_led_work, inactivity_led_work_handler);

static void inactivity_led_work_handler(struct k_work *work)
{
	int64_t remaining_ms = 0;

	ARG_UNUSED(work);

	if (!inactivity_led_ready) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&inactivity_lock);
	int64_t elapsed_ms = k_uptime_get() - last_activity_ms;

	if (elapsed_ms >= INACTIVITY_TIMEOUT_MS) {
		inactivity_led_on = true;
		(void)gpio_pin_set_dt(&inactivity_led, 1);
	} else {
		remaining_ms = INACTIVITY_TIMEOUT_MS - elapsed_ms;
	}
	k_spin_unlock(&inactivity_lock, key);

	if (remaining_ms > 0) {
		(void)k_work_reschedule(&inactivity_led_work, K_MSEC(remaining_ms));
	}
}

static void inactivity_led_init(void)
{
	if (gpio_is_ready_dt(&inactivity_led) &&
	    gpio_pin_configure_dt(&inactivity_led, GPIO_OUTPUT_INACTIVE) == 0) {
		k_spinlock_key_t key = k_spin_lock(&inactivity_lock);

		last_activity_ms = k_uptime_get();
		inactivity_led_on = false;
		inactivity_led_ready = true;
		k_spin_unlock(&inactivity_lock, key);

		(void)k_work_reschedule(&inactivity_led_work, K_MSEC(INACTIVITY_TIMEOUT_MS));
	}
}

void status_led_uart1_activity(void)
{
	bool need_reschedule = false;

	if (!inactivity_led_ready) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&inactivity_lock);

	last_activity_ms = k_uptime_get();
	if (inactivity_led_on) {
		inactivity_led_on = false;
		(void)gpio_pin_set_dt(&inactivity_led, 0);
		need_reschedule = true;
	}
	k_spin_unlock(&inactivity_lock, key);

	if (need_reschedule) {
		(void)k_work_reschedule(&inactivity_led_work, K_MSEC(INACTIVITY_TIMEOUT_MS));
	}
}
#else
static inline void inactivity_led_init(void) {}
void status_led_uart1_activity(void) {}
#endif

void status_led_init(void)
{
	uart1_led_init();
	uart3_led_init();
	inactivity_led_init();
}

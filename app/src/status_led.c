/*
 * Board status LEDs (all-OFF = healthy):
 *
 * - led1 (green, LD2): ON when USB Ethernet is down or has no IPv4 address.
 * - led0 (blue,  LD1): ON when any enabled gateway service has no TCP client.
 * - led2 (red,   LD3): ON when no UART or Thread RCP bridge data activity has
 *   occurred for CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC seconds
 *   (default 600 s / 10 min). ToF streaming is intentionally excluded.
 */

#include "status_led.h"

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

/* -------------------------------------------------------------------------
 * Green LED (led1 / LD2): ON when Ethernet is down or has no IPv4 address
 * ------------------------------------------------------------------------- */
#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led1))
static const struct gpio_dt_spec net_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static bool net_led_ready;

static void net_led_init(void)
{
	/* Start ON until Ethernet is UP and an IPv4 address is assigned. */
	if (gpio_is_ready_dt(&net_led) &&
	    gpio_pin_configure_dt(&net_led, GPIO_OUTPUT_ACTIVE) == 0) {
		net_led_ready = true;
	}
}

void status_led_net_set_ready(bool ready)
{
	if (net_led_ready) {
		(void)gpio_pin_set_dt(&net_led, ready ? 0 : 1);
	}
}
#else
static inline void net_led_init(void) {}
void status_led_net_set_ready(bool ready) { ARG_UNUSED(ready); }
#endif

/* -------------------------------------------------------------------------
 * Blue LED (led0 / LD1): ON when any enabled gateway service is disconnected
 * ------------------------------------------------------------------------- */
#if defined(CONFIG_APP_STATUS_LED) && DT_NODE_EXISTS(DT_ALIAS(led0))
#define REQUIRED_SERVICES_MASK \
	(STATUS_LED_SVC_UART | \
	 (IS_ENABLED(CONFIG_APP_THREAD_RCP_GATE) ? STATUS_LED_SVC_THREAD_RCP : 0U) | \
	 (IS_ENABLED(CONFIG_APP_TOF_TCP_GATE) ? STATUS_LED_SVC_TOF : 0U))

static const struct gpio_dt_spec svc_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool svc_led_ready;
static uint32_t connected_services;
static struct k_spinlock svc_led_lock;

static void svc_led_init(void)
{
	/* Start ON until every enabled gateway service has a connected client. */
	if (gpio_is_ready_dt(&svc_led) &&
	    gpio_pin_configure_dt(&svc_led, GPIO_OUTPUT_ACTIVE) == 0) {
		svc_led_ready = true;
	}
}

void status_led_service_set_connected(enum status_led_service svc, bool connected)
{
	k_spinlock_key_t key = k_spin_lock(&svc_led_lock);

	if (connected) {
		connected_services |= (uint32_t)svc;
	} else {
		connected_services &= ~(uint32_t)svc;
	}

	if (svc_led_ready) {
		bool all_connected =
			(connected_services & REQUIRED_SERVICES_MASK) == REQUIRED_SERVICES_MASK;

		(void)gpio_pin_set_dt(&svc_led, all_connected ? 0 : 1);
	}

	k_spin_unlock(&svc_led_lock, key);
}
#else
static inline void svc_led_init(void) {}
void status_led_service_set_connected(enum status_led_service svc, bool connected)
{
	ARG_UNUSED(svc);
	ARG_UNUSED(connected);
}
#endif

/* -------------------------------------------------------------------------
 * Red LED (led2 / LD3): ON after 10 minutes with no gateway data activity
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

void status_led_activity(void)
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
void status_led_activity(void) {}
#endif

void status_led_init(void)
{
	net_led_init();
	svc_led_init();
	inactivity_led_init();
}

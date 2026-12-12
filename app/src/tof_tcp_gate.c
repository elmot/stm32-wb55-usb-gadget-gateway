/*
 * X-NUCLEO-53L1A1 (VL53L1X Time-of-Flight sensor) -> NDJSON TCP server (port 4503)
 *
 * Hardware mapping on NUCLEO-WB55RG + X-NUCLEO-53L1A1 (UM2359):
 *   - I2C bus:    arduino_i2c (&i2c1, PB8 SCL / PB9 SDA, 400 kHz)
 *   - Expander 1: STMPE1600 @ 0x42, GPIO 15 -> center VL53L1X XSHUT (active-low)
 *   - Expander 2: STMPE1600 @ 0x43, GPIO 14/15 -> left/right satellite XSHUT_L/R
 *   - Sensor:     VL53L1X center sensor @ 0x29 (7-bit I2C address)
 *
 * Streams newline-delimited JSON (NDJSON) readings at CONFIG_APP_TOF_RATE_HZ
 * (default 4 Hz / 250 ms hardware-timed autonomous continuous ranging) to the
 * connected TCP client on CONFIG_APP_TOF_TCP_PORT (default 4503).
 */

#include "tof_tcp_gate.h"
#include "status_led.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "vl53l1_api.h"
#include "vl53l1_platform.h"

LOG_MODULE_REGISTER(tof_tcp_gate, LOG_LEVEL_INF);

#define TOF_THREAD_STACK_SIZE    2560
#define TOF_THREAD_PRIORITY      6

#define EXP1_CENTER_XSHUT_PIN    15U
#define EXP2_LEFT_XSHUT_PIN      14U
#define EXP2_RIGHT_XSHUT_PIN     15U

#define TOF_I2C_MAX_WRITE_LEN    256U
#define TOF_TCP_SEND_TIMEOUT_SEC 2
#define TOF_JSON_BUF_SIZE        192U

static const struct i2c_dt_spec tof_i2c = {
	.bus = DEVICE_DT_GET(DT_NODELABEL(arduino_i2c)),
	.addr = CONFIG_APP_TOF_I2C_ADDR,
};

#if DT_NODE_EXISTS(DT_NODELABEL(expander1_x_nucleo_53l1a1))
static const struct device *const exp1_dev =
	DEVICE_DT_GET(DT_NODELABEL(expander1_x_nucleo_53l1a1));
#else
static const struct device *const exp1_dev = NULL;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(expander2_x_nucleo_53l1a1))
static const struct device *const exp2_dev =
	DEVICE_DT_GET(DT_NODELABEL(expander2_x_nucleo_53l1a1));
#else
static const struct device *const exp2_dev = NULL;
#endif

/* Static storage to avoid placing the multi-KB VL53L1X state on a thread stack. */
static VL53L1_Dev_t vl53l1_dev;
static uint8_t vl53l1_i2c_tx_buf[TOF_I2C_MAX_WRITE_LEN + 2U];
static bool sensor_initialized;

K_THREAD_STACK_DEFINE(tof_server_stack, TOF_THREAD_STACK_SIZE);
static struct k_thread tof_server_thread;

/* =========================================================================
 * ST VL53L1X Platform Abstraction Layer (I2C + timing over Zephyr APIs)
 * ========================================================================= */

VL53L1_Error VL53L1_WriteMulti(VL53L1_Dev_t *pdev, uint16_t reg,
			       uint8_t *pdata, uint32_t count)
{
	int err;

	if (pdev == NULL || pdev->i2c == NULL || pdata == NULL ||
	    count > TOF_I2C_MAX_WRITE_LEN) {
		return VL53L1_ERROR_INVALID_PARAMS;
	}

	sys_put_be16(reg, &vl53l1_i2c_tx_buf[0]);
	memcpy(&vl53l1_i2c_tx_buf[2], pdata, count);

	err = i2c_write_dt(pdev->i2c, vl53l1_i2c_tx_buf, count + 2U);
	if (err < 0) {
		LOG_ERR("VL53L1X I2C write reg 0x%04x len %u failed (%d)",
			reg, count, err);
		return VL53L1_ERROR_CONTROL_INTERFACE;
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_ReadMulti(VL53L1_Dev_t *pdev, uint16_t reg,
			      uint8_t *pdata, uint32_t count)
{
	uint8_t reg_buf[2];
	int err;

	if (pdev == NULL || pdev->i2c == NULL || pdata == NULL) {
		return VL53L1_ERROR_INVALID_PARAMS;
	}

	sys_put_be16(reg, reg_buf);

	err = i2c_write_read_dt(pdev->i2c, reg_buf, sizeof(reg_buf), pdata, count);
	if (err < 0) {
		LOG_ERR("VL53L1X I2C read reg 0x%04x len %u failed (%d)",
			reg, count, err);
		return VL53L1_ERROR_CONTROL_INTERFACE;
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WrByte(VL53L1_Dev_t *pdev, uint16_t reg, uint8_t data)
{
	return VL53L1_WriteMulti(pdev, reg, &data, 1U);
}

VL53L1_Error VL53L1_WrWord(VL53L1_Dev_t *pdev, uint16_t reg, uint16_t data)
{
	uint8_t buf[2];

	sys_put_be16(data, buf);
	return VL53L1_WriteMulti(pdev, reg, buf, sizeof(buf));
}

VL53L1_Error VL53L1_WrDWord(VL53L1_Dev_t *pdev, uint16_t reg, uint32_t data)
{
	uint8_t buf[4];

	sys_put_be32(data, buf);
	return VL53L1_WriteMulti(pdev, reg, buf, sizeof(buf));
}

VL53L1_Error VL53L1_RdByte(VL53L1_Dev_t *pdev, uint16_t reg, uint8_t *pdata)
{
	return VL53L1_ReadMulti(pdev, reg, pdata, 1U);
}

VL53L1_Error VL53L1_RdWord(VL53L1_Dev_t *pdev, uint16_t reg, uint16_t *pdata)
{
	uint8_t buf[2];
	VL53L1_Error status = VL53L1_ReadMulti(pdev, reg, buf, sizeof(buf));

	if (status == VL53L1_ERROR_NONE) {
		*pdata = sys_get_be16(buf);
	}

	return status;
}

VL53L1_Error VL53L1_RdDWord(VL53L1_Dev_t *pdev, uint16_t reg, uint32_t *pdata)
{
	uint8_t buf[4];
	VL53L1_Error status = VL53L1_ReadMulti(pdev, reg, buf, sizeof(buf));

	if (status == VL53L1_ERROR_NONE) {
		*pdata = sys_get_be32(buf);
	}

	return status;
}

VL53L1_Error VL53L1_WaitUs(VL53L1_Dev_t *pdev, int32_t wait_us)
{
	ARG_UNUSED(pdev);

	if (wait_us <= 0) {
		return VL53L1_ERROR_NONE;
	}

	if (wait_us >= 1000) {
		k_msleep(wait_us / 1000);
		wait_us %= 1000;
	}

	if (wait_us > 0) {
		k_busy_wait((uint32_t)wait_us);
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitMs(VL53L1_Dev_t *pdev, int32_t wait_ms)
{
	ARG_UNUSED(pdev);

	if (wait_ms > 0) {
		k_msleep(wait_ms);
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GetTickCount(uint32_t *ptime_ms)
{
	*ptime_ms = k_uptime_get_32();
	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitValueMaskEx(VL53L1_Dev_t *dev, uint32_t timeout,
				    uint16_t reg, uint8_t val,
				    uint8_t mask, uint32_t delay)
{
	uint32_t start_ms = k_uptime_get_32();
	uint32_t poll_delay_ms = (delay > 0U) ? delay : 5U;

	dev->new_data_ready_poll_duration_ms = 0U;

	while (true) {
		uint8_t byte_val = 0U;
		VL53L1_Error status = VL53L1_RdByte(dev, reg, &byte_val);

		if (status != VL53L1_ERROR_NONE) {
			return status;
		}

		if ((byte_val & mask) == val) {
			return VL53L1_ERROR_NONE;
		}

		dev->new_data_ready_poll_duration_ms = k_uptime_get_32() - start_ms;
		if (dev->new_data_ready_poll_duration_ms >= timeout) {
			return VL53L1_ERROR_TIME_OUT;
		}

		k_msleep((int32_t)poll_delay_ms);
	}
}

/* =========================================================================
 * X-NUCLEO-53L1A1 Hardware Control & VL53L1X Initialization
 * ========================================================================= */

static int tof_hw_reset_and_enable(void)
{
	int err;

	if (!device_is_ready(tof_i2c.bus)) {
		LOG_ERR("Arduino I2C bus is not ready");
		return -ENODEV;
	}

	/* Keep optional left/right breakout sensors in reset so they never collide at 0x29. */
	if (exp2_dev != NULL && device_is_ready(exp2_dev)) {
		(void)gpio_pin_configure(exp2_dev, EXP2_LEFT_XSHUT_PIN, GPIO_OUTPUT_LOW);
		(void)gpio_pin_configure(exp2_dev, EXP2_RIGHT_XSHUT_PIN, GPIO_OUTPUT_LOW);
	}

	if (exp1_dev != NULL && device_is_ready(exp1_dev)) {
		err = gpio_pin_configure(exp1_dev, EXP1_CENTER_XSHUT_PIN, GPIO_OUTPUT_LOW);
		if (err < 0) {
			LOG_ERR("Failed to assert XSHUT via STMPE1600@0x42 (%d)", err);
			return err;
		}
		k_msleep(5);

		err = gpio_pin_set(exp1_dev, EXP1_CENTER_XSHUT_PIN, 1);
		if (err < 0) {
			LOG_ERR("Failed to release XSHUT via STMPE1600@0x42 (%d)", err);
			return err;
		}
		/* VL53L1X max boot time after XSHUT rising edge is 1.2 ms. */
		k_msleep(5);
	} else {
		LOG_WRN("STMPE1600@0x42 not ready; probing VL53L1X@0x%02x directly",
			tof_i2c.addr);
	}

	return 0;
}

static int tof_sensor_init(void)
{
	VL53L1_Error status;
	uint32_t inter_ms;
	uint32_t budget_ms;
	int err;

	sensor_initialized = false;

	err = tof_hw_reset_and_enable();
	if (err < 0) {
		return err;
	}

	memset(&vl53l1_dev, 0, sizeof(vl53l1_dev));
	vl53l1_dev.i2c = &tof_i2c;

	status = VL53L1_WaitDeviceBooted(&vl53l1_dev);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_WaitDeviceBooted failed (%d)", status);
		return -EIO;
	}

	status = VL53L1_DataInit(&vl53l1_dev);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_DataInit failed (%d)", status);
		return -EIO;
	}

	status = VL53L1_StaticInit(&vl53l1_dev);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_StaticInit failed (%d)", status);
		return -EIO;
	}

	status = VL53L1_SetPresetMode(&vl53l1_dev, VL53L1_PRESETMODE_AUTONOMOUS);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_SetPresetMode failed (%d)", status);
		return -EIO;
	}

	status = VL53L1_SetDistanceMode(&vl53l1_dev,
					(VL53L1_DistanceModes)CONFIG_APP_TOF_DISTANCE_MODE);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_SetDistanceMode(%d) failed (%d)",
			CONFIG_APP_TOF_DISTANCE_MODE, status);
		return -EINVAL;
	}

	inter_ms = 1000U / (uint32_t)CONFIG_APP_TOF_RATE_HZ;
	if (inter_ms < 40U) {
		inter_ms = 40U;
	}

	/*
	 * VL53L1_PRESETMODE_AUTONOMOUS requires timing budget > 26.6 ms and
	 * strictly smaller than the inter-measurement period.
	 */
	budget_ms = (uint32_t)CONFIG_APP_TOF_TIMING_BUDGET_MS;
	if (budget_ms > inter_ms - 10U) {
		budget_ms = inter_ms - 10U;
	}
	if (budget_ms < 30U) {
		budget_ms = 30U;
	}

	status = VL53L1_SetMeasurementTimingBudgetMicroSeconds(&vl53l1_dev,
							       budget_ms * 1000U);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_SetMeasurementTimingBudget(%u ms) failed (%d)",
			budget_ms, status);
		return -EINVAL;
	}

	status = VL53L1_SetInterMeasurementPeriodMilliSeconds(&vl53l1_dev, inter_ms);
	if (status != VL53L1_ERROR_NONE) {
		LOG_ERR("VL53L1_SetInterMeasurementPeriod(%u ms) failed (%d)",
			inter_ms, status);
		return -EINVAL;
	}

	sensor_initialized = true;
	LOG_INF("VL53L1X ready (mode=%d, rate=%d Hz, period=%u ms, budget=%u ms)",
		CONFIG_APP_TOF_DISTANCE_MODE, CONFIG_APP_TOF_RATE_HZ,
		inter_ms, budget_ms);
	return 0;
}

/* =========================================================================
 * TCP JSON Server (port 4503)
 * ========================================================================= */

static void fp1616_to_hundredths(FixPoint1616_t fp, uint32_t *whole, uint32_t *frac)
{
	uint32_t w = fp >> 16;
	uint32_t f = (uint32_t)((((uint64_t)(fp & 0xFFFFU) * 100U) + 32768U) >> 16);

	if (f >= 100U) {
		w += 1U;
		f -= 100U;
	}

	*whole = w;
	*frac = f;
}

static int tcp_send_all(int sock, const uint8_t *buf, size_t len)
{
	size_t offset = 0U;

	while (offset < len) {
		ssize_t sent = zsock_send(sock, buf + offset, len - offset, 0);

		if (sent < 0) {
			if (errno == EINTR) {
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

static bool tcp_client_still_connected(int sock)
{
	uint8_t discard[32];

	while (true) {
		ssize_t n = zsock_recv(sock, discard, sizeof(discard), ZSOCK_MSG_DONTWAIT);

		if (n == 0) {
			return false;
		}

		if (n < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				return true;
			}
			if (errno == EINTR) {
				continue;
			}
			return false;
		}
	}
}

static int send_error_json(int sock, const char *err_code)
{
	char buf[96];
	int len = snprintk(buf, sizeof(buf),
			   "{\"ts_ms\":%lld,\"error\":\"%s\"}\n",
			   (long long)k_uptime_get(), err_code);

	if (len <= 0 || (size_t)len >= sizeof(buf)) {
		return -ENOMEM;
	}

	return tcp_send_all(sock, (const uint8_t *)buf, (size_t)len);
}

static int send_measurement_json(int sock, const VL53L1_RangingMeasurementData_t *meas)
{
	char buf[TOF_JSON_BUF_SIZE];
	uint32_t sig_w, sig_f;
	uint32_t amb_w, amb_f;
	uint32_t spads = ((uint32_t)meas->EffectiveSpadRtnCount + 128U) >> 8;
	bool valid = (meas->RangeStatus == VL53L1_RANGESTATUS_RANGE_VALID);

	fp1616_to_hundredths(meas->SignalRateRtnMegaCps, &sig_w, &sig_f);
	fp1616_to_hundredths(meas->AmbientRateRtnMegaCps, &amb_w, &amb_f);

	int len = snprintk(buf, sizeof(buf),
			   "{\"ts_ms\":%lld,\"distance_mm\":%d,\"status\":%u,"
			   "\"valid\":%s,\"signal_mcps\":%u.%02u,"
			   "\"ambient_mcps\":%u.%02u,\"spads\":%u}\n",
			   (long long)k_uptime_get(),
			   (int)meas->RangeMilliMeter,
			   (unsigned int)meas->RangeStatus,
			   valid ? "true" : "false",
			   sig_w, sig_f,
			   amb_w, amb_f,
			   spads);

	if (len <= 0 || (size_t)len >= sizeof(buf)) {
		return -ENOMEM;
	}

	return tcp_send_all(sock, (const uint8_t *)buf, (size_t)len);
}

static int create_listen_socket(void)
{
	int sock;
	int opt = 1;
	struct net_sockaddr_in bind_addr;

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		LOG_ERR("Failed to create ToF TCP socket (%d)", errno);
		return -errno;
	}

	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR,
			       &opt, sizeof(opt));

	memset(&bind_addr, 0, sizeof(bind_addr));
	bind_addr.sin_family = NET_AF_INET;
	bind_addr.sin_addr.s_addr = net_htonl(NET_INADDR_ANY);
	bind_addr.sin_port = net_htons(CONFIG_APP_TOF_TCP_PORT);

	if (zsock_bind(sock, (struct net_sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		int err = -errno;

		LOG_ERR("Failed to bind ToF TCP port %d (%d)",
			CONFIG_APP_TOF_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	if (zsock_listen(sock, 1) < 0) {
		int err = -errno;

		LOG_ERR("Failed to listen on ToF TCP port %d (%d)",
			CONFIG_APP_TOF_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	return sock;
}

static void handle_client_session(int client_sock)
{
	int nodelay = 1;
	struct zsock_timeval snd_tv = {
		.tv_sec = TOF_TCP_SEND_TIMEOUT_SEC,
		.tv_usec = 0,
	};
	bool ranging_active = false;

	(void)zsock_setsockopt(client_sock, NET_IPPROTO_TCP, ZSOCK_TCP_NODELAY,
			       &nodelay, sizeof(nodelay));
	(void)zsock_setsockopt(client_sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO,
			       &snd_tv, sizeof(snd_tv));

	status_led_service_set_connected(STATUS_LED_SVC_TOF, true);

	while (tcp_client_still_connected(client_sock)) {
		if (!sensor_initialized) {
			if (tof_sensor_init() != 0) {
				if (send_error_json(client_sock, "sensor_unavailable") < 0) {
					break;
				}
				k_msleep(1000);
				continue;
			}
		}

		if (!ranging_active) {
			VL53L1_Error status = VL53L1_StartMeasurement(&vl53l1_dev);

			if (status != VL53L1_ERROR_NONE) {
				LOG_ERR("VL53L1_StartMeasurement failed (%d)", status);
				sensor_initialized = false;
				if (send_error_json(client_sock, "start_failed") < 0) {
					break;
				}
				k_msleep(1000);
				continue;
			}
			ranging_active = true;
		}

		VL53L1_Error status = VL53L1_WaitMeasurementDataReady(&vl53l1_dev);

		if (status != VL53L1_ERROR_NONE) {
			LOG_WRN("VL53L1_WaitMeasurementDataReady failed (%d)", status);
			(void)VL53L1_StopMeasurement(&vl53l1_dev);
			ranging_active = false;
			sensor_initialized = false;
			if (send_error_json(client_sock, "read_timeout") < 0) {
				break;
			}
			k_msleep(500);
			continue;
		}

		VL53L1_RangingMeasurementData_t meas;

		status = VL53L1_GetRangingMeasurementData(&vl53l1_dev, &meas);
		if (status != VL53L1_ERROR_NONE) {
			LOG_WRN("VL53L1_GetRangingMeasurementData failed (%d)", status);
			(void)VL53L1_StopMeasurement(&vl53l1_dev);
			ranging_active = false;
			sensor_initialized = false;
			if (send_error_json(client_sock, "read_failed") < 0) {
				break;
			}
			k_msleep(500);
			continue;
		}

		status = VL53L1_ClearInterruptAndStartMeasurement(&vl53l1_dev);
		if (status != VL53L1_ERROR_NONE) {
			LOG_WRN("VL53L1_ClearInterruptAndStartMeasurement failed (%d)", status);
			(void)VL53L1_StopMeasurement(&vl53l1_dev);
			ranging_active = false;
			sensor_initialized = false;
		}

		/* Skip first synchronization interrupt after StartMeasurement(). */
		if (meas.RangeStatus == VL53L1_RANGESTATUS_SYNCRONISATION_INT) {
			continue;
		}

		if (send_measurement_json(client_sock, &meas) < 0) {
			LOG_INF("ToF TCP client disconnected on send");
			break;
		}
	}

	if (ranging_active) {
		(void)VL53L1_StopMeasurement(&vl53l1_dev);
	}

	(void)zsock_shutdown(client_sock, ZSOCK_SHUT_RDWR);
	(void)zsock_close(client_sock);
	status_led_service_set_connected(STATUS_LED_SVC_TOF, false);
	LOG_INF("ToF TCP session closed");
}

static void tof_server_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int listen_sock = -1;

	/* Probe and configure VL53L1X at boot (non-fatal if shield is absent). */
	if (tof_sensor_init() != 0) {
		LOG_WRN("VL53L1X initial probe failed; will retry on client connect");
	}

	while (listen_sock < 0) {
		listen_sock = create_listen_socket();
		if (listen_sock < 0) {
			k_msleep(500);
		}
	}

	LOG_INF("VL53L1X JSON TCP server listening on port %d (%d Hz)",
		CONFIG_APP_TOF_TCP_PORT, CONFIG_APP_TOF_RATE_HZ);

	while (true) {
		struct net_sockaddr_in peer_addr;
		net_socklen_t peer_len = sizeof(peer_addr);

		int client_sock = zsock_accept(listen_sock,
					       (struct net_sockaddr *)&peer_addr,
					       &peer_len);
		if (client_sock < 0) {
			LOG_ERR("ToF accept() failed (%d)", errno);
			k_msleep(100);
			continue;
		}

#if defined(CONFIG_LOG)
		char peer_str[NET_IPV4_ADDR_LEN];

		LOG_INF("Accepted ToF TCP client %s:%u",
			net_addr_ntop(NET_AF_INET, &peer_addr.sin_addr,
				      peer_str, sizeof(peer_str)),
			net_ntohs(peer_addr.sin_port));
#endif

		handle_client_session(client_sock);
	}
}

int tof_tcp_gate_start(void)
{
	k_thread_create(&tof_server_thread, tof_server_stack,
			K_THREAD_STACK_SIZEOF(tof_server_stack),
			tof_server_entry, NULL, NULL, NULL,
			TOF_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&tof_server_thread, "tof_tcp_gate");

	return 0;
}

/*
 * STM32WB55 Cortex-M0+ Thread RCP (stm32wb5x_Thread_RCP_fw.bin) <-> TCP gateway
 *
 * Bridges Spinel HDLC byte streams between TCP port CONFIG_APP_THREAD_RCP_TCP_PORT
 * (default 4502) and the STM32WB55 Cortex-M0+ Thread RCP wireless coprocessor
 * over the IPCC / SRAM2A mailbox transport layer.
 *
 * Data paths (matching ST's STM32CubeWB Thread_RCP M4 reference):
 *   - Host TCP -> M0+: writes HDLC chunks (<= 255 B, split on 0x7E frame ends)
 *     into ThreadCliCmdBuffer (cmdcode = 0x0) and triggers TL_CLI_SendCmd()
 *     once IPCC channel 5 is free.
 *   - M0+ -> Host TCP: receives RCP_Packet_t notifications via
 *     TL_THREAD_NotReceived() on IPCC channel 3, buffers payload into a ring
 *     buffer, ACKs via TL_THREAD_SendAck() (with lossless deferred-ACK
 *     backpressure if the ring buffer is full), and streams bytes to TCP.
 *   - M0+ Reset ('R'): attempts soft CPU2-only restart via SHCI_C2_Reinit() so
 *     USB Ethernet and port 4501 stay up; optionally falls back to cold reboot.
 */

#include "thread_rcp_gate.h"
#include "status_led.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/ring_buffer.h>

/* ST STM32WB WPAN IPCC / SHCI / Mailbox headers (included after Zephyr headers) */
#include "app_conf.h"
#include "stm32_wpan_common.h"
#include "tl.h"
#include "mbox_def.h"
#include "shci.h"
#include "shci_tl.h"

LOG_MODULE_REGISTER(thread_rcp_gate, LOG_LEVEL_INF);

#define RF_NODE DT_NODELABEL(ble_rf)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(RF_NODE),
	     "Devicetree node 'ble_rf' must be enabled for STM32WB Thread RCP");

#define STM32_IPCC_RX_IRQ      DT_IRQ_BY_NAME(RF_NODE, rx, irq)
#define STM32_IPCC_RX_IRQ_PRIO DT_IRQ_BY_NAME(RF_NODE, rx, priority)
#define STM32_IPCC_TX_IRQ      DT_IRQ_BY_NAME(RF_NODE, tx, irq)
#define STM32_IPCC_TX_IRQ_PRIO DT_IRQ_BY_NAME(RF_NODE, tx, priority)

BUILD_ASSERT(STM32_IPCC_RX_IRQ == IPCC_C1_RX_IRQn,
	     "Unexpected IRQ number for IPCC RX");
BUILD_ASSERT(STM32_IPCC_TX_IRQ == IPCC_C1_TX_IRQn,
	     "Unexpected IRQ number for IPCC TX");

static const struct stm32_pclken rf_clk_cfg[] = STM32_DT_CLOCKS(RF_NODE);

/*
 * M0+ <-> M4 RCP notification payload layout (from STM32CubeWB
 * stm32wbxx_core_interface_def.h).
 */
#define RCP_PACKET_BUFFER_SIZE 256U
#define RCP_CLI_MAX_CHUNK_SIZE 255U
#define HDLC_FLAG_BYTE         0x7EU

typedef PACKED_STRUCT {
	uint32_t RCP_packetCnt;
	uint32_t RCP_packetLength;
	uint8_t  RCP_packetPayload[RCP_PACKET_BUFFER_SIZE];
} RCP_Packet_t;

#define RCP_EVT_QUEUE_LENGTH 5U
#define RCP_POOL_SIZE (RCP_EVT_QUEUE_LENGTH * 4U * \
	DIVC((sizeof(TL_PacketHeader_t) + TL_EVT_HDR_SIZE + 255U), 4U))

/* Shared SRAM2A (Zephyr SRAM1 @ 0x20030000) mailbox buffers */
PLACE_IN_SECTION("MB_MEM1") ALIGN(4) static TL_TH_Config_t ThreadConfigBuffer;
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static uint8_t EvtPool[RCP_POOL_SIZE];
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static TL_CmdPacket_t SystemCmdBuffer;
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static uint8_t
	SystemSpareEvtBuffer[sizeof(TL_PacketHeader_t) + TL_EVT_HDR_SIZE + 255U];
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static TL_CmdPacket_t ThreadOtCmdBuffer;
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static uint8_t
	ThreadNotifRspEvtBuffer[sizeof(TL_PacketHeader_t) + TL_EVT_HDR_SIZE +
				sizeof(RCP_Packet_t)];
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static TL_CmdPacket_t ThreadCliCmdBuffer;
PLACE_IN_SECTION("MB_MEM2") ALIGN(4) static TL_CmdPacket_t ThreadCliNotBuffer;

#define RCP_TCP_SERVER_STACK_SIZE 3072
#define RCP_TO_TCP_STACK_SIZE     2560
#define RCP_THREAD_PRIORITY       K_PRIO_PREEMPT(7)

#define RCP_TCP_RX_CHUNK_SIZE     512
#define RCP_TCP_TX_CHUNK_SIZE     256

#define C2_READY_TIMEOUT_MS       1500
#define C2_SHCI_CMD_TIMEOUT_MS    2000
#define C2_CLI_TX_TIMEOUT_MS      500
#define C2_DEEPSLEEP_TIMEOUT_MS   500

RING_BUF_DECLARE(rcp_rx_ring, CONFIG_APP_THREAD_RCP_RX_RING_BUF_SIZE);

static K_SEM_DEFINE(c2_ready_sem, 0, 1);
static K_SEM_DEFINE(sys_cmd_rsp_sem, 0, 1);
static K_SEM_DEFINE(rcp_rx_sem, 0, 1);
static K_SEM_DEFINE(rcp_to_tcp_done_sem, 0, 1);
static K_MUTEX_DEFINE(c2_mutex);

static atomic_t c2_ready = ATOMIC_INIT(0);
static atomic_t c2_fus_running = ATOMIC_INIT(0);
static atomic_t shci_timed_out = ATOMIC_INIT(0);
static atomic_t m0_reset_requested = ATOMIC_INIT(0);

static atomic_t client_active = ATOMIC_INIT(0);
static atomic_t session_closing = ATOMIC_INIT(0);
static atomic_t session_closing_ack_needed = ATOMIC_INIT(0);
static atomic_t notif_deferred = ATOMIC_INIT(0);

static TL_EvtPacket_t *volatile deferred_notif_pkt;
static int active_client_sock = -1;

static K_THREAD_STACK_DEFINE(rcp_tcp_server_stack, RCP_TCP_SERVER_STACK_SIZE);
static K_THREAD_STACK_DEFINE(rcp_to_tcp_stack, RCP_TO_TCP_STACK_SIZE);
static struct k_thread rcp_tcp_server_thread;
static struct k_thread rcp_to_tcp_thread;

/* --------------------------------------------------------------------------
 * ST WPAN SHCI / TL callbacks
 * -------------------------------------------------------------------------- */

static void syscmd_status_not(SHCI_TL_CmdStatus_t status)
{
	LOG_DBG("SHCI cmd status: %d", status);
}

static void sysevt_received(void *p_payload)
{
	tSHCI_UserEvtRxParam *param = (tSHCI_UserEvtRxParam *)p_payload;
	TL_AsynchEvt_t *sys_evt =
		(TL_AsynchEvt_t *)param->pckt->evtserial.evt.payload;

	switch (sys_evt->subevtcode) {
	case SHCI_SUB_EVT_CODE_READY: {
		SHCI_C2_Ready_Evt_t *ready_evt =
			(SHCI_C2_Ready_Evt_t *)sys_evt->payload;

		if (ready_evt->sysevt_ready_rsp == FUS_FW_RUNNING) {
			/* Per ST AN5289, do not release buffer when FUS reports READY. */
			param->status = SHCI_TL_UserEventFlow_Disable;
			atomic_set(&c2_fus_running, 1);
		} else {
			atomic_set(&c2_fus_running, 0);
		}
		k_sem_give(&c2_ready_sem);
		break;
	}
	case SHCI_SUB_EVT_ERROR_NOTIF:
		LOG_ERR("CPU2 system error notification: 0x%02x", sys_evt->payload[0]);
		break;
	default:
		LOG_DBG("CPU2 system event subevtcode: 0x%04x", sys_evt->subevtcode);
		break;
	}
}

void shci_notify_asynch_evt(void *pdata)
{
	ARG_UNUSED(pdata);
	shci_user_evt_proc();
}

void shci_cmd_resp_release(uint32_t flag)
{
	ARG_UNUSED(flag);
	k_sem_give(&sys_cmd_rsp_sem);
}

void shci_cmd_resp_wait(uint32_t timeout)
{
	uint32_t wait_ms = (timeout > C2_SHCI_CMD_TIMEOUT_MS)
			 ? C2_SHCI_CMD_TIMEOUT_MS
			 : timeout;

	if (k_sem_take(&sys_cmd_rsp_sem, K_MSEC(wait_ms)) != 0) {
		/*
		 * shci_send() unconditionally copies evt.plen + TL_EVT_HDR_SIZE bytes
		 * from SystemCmdBuffer into a 16-byte stack buffer. Synthesize a
		 * short error CC event so a timeout can never overflow the stack.
		 */
		const uint8_t synth_rsp[] = {
			TL_SYSRSP_PKT_TYPE,
			TL_BLEEVT_CC_OPCODE,
			4U,                         /* plen */
			0U,                         /* numcmd */
			0U, 0U,                     /* cmdcode */
			SHCI_FUS_CMD_NOT_SUPPORTED, /* status */
		};

		memcpy(&SystemCmdBuffer, synth_rsp, sizeof(synth_rsp));
		atomic_set(&shci_timed_out, 1);
		LOG_ERR("SHCI command response timed out (%u ms)", wait_ms);
	}
}

void TL_TRACES_EvtReceived(TL_EvtPacket_t *hcievt)
{
	/* Always release M0+ trace buffers back to the memory manager pool. */
	TL_MM_EvtDone(hcievt);
}

void TL_THREAD_CliNotReceived(TL_EvtPacket_t *Notbuffer)
{
	ARG_UNUSED(Notbuffer);
	TL_THREAD_CliSendAck();
}

void TL_THREAD_NotReceived(TL_EvtPacket_t *Notbuffer)
{
	const RCP_Packet_t *pkt =
		(const RCP_Packet_t *)Notbuffer->evtserial.evt.payload;
	uint32_t len = pkt->RCP_packetLength;

	/*
	 * Single-byte 'R' is ST's M0+ -> M4 reset command (valid Spinel HDLC
	 * frames are at least 5 bytes). Handle in thread context before ACKing.
	 */
	if (len == 1U && pkt->RCP_packetPayload[0] == (uint8_t)'R') {
		atomic_set(&m0_reset_requested, 1);
		k_sem_give(&rcp_rx_sem);
		return;
	}

	if (len == 0U || len > RCP_PACKET_BUFFER_SIZE) {
		TL_THREAD_SendAck();
		return;
	}

	if (atomic_get(&client_active) == 0 || atomic_get(&session_closing) != 0) {
		/* Always ACK while disconnected so M0+ never blocks on IPCC CH3. */
		TL_THREAD_SendAck();
		return;
	}

	if (ring_buf_space_get(&rcp_rx_ring) >= len) {
		(void)ring_buf_put(&rcp_rx_ring, pkt->RCP_packetPayload, len);
		TL_THREAD_SendAck();
		k_sem_give(&rcp_rx_sem);
	} else {
		/*
		 * IPCC CH3 RX is masked until TL_THREAD_SendAck(), so Notbuffer
		 * stays owned by M4 until rcp_to_tcp drains space and ACKs.
		 */
		deferred_notif_pkt = Notbuffer;
		atomic_set(&notif_deferred, 1);
		k_sem_give(&rcp_rx_sem);
	}
}

/* --------------------------------------------------------------------------
 * CPU2 / IPCC / Thread RCP initialization and reset
 * -------------------------------------------------------------------------- */

static void ipcc_clear_all_channels(void)
{
	const uint32_t all_ch =
		LL_IPCC_CHANNEL_1 | LL_IPCC_CHANNEL_2 | LL_IPCC_CHANNEL_3 |
		LL_IPCC_CHANNEL_4 | LL_IPCC_CHANNEL_5 | LL_IPCC_CHANNEL_6;

	LL_C1_IPCC_ClearFlag_CHx(IPCC, all_ch);
	LL_C2_IPCC_ClearFlag_CHx(IPCC, all_ch);
	LL_C1_IPCC_DisableTransmitChannel(IPCC, all_ch);
	LL_C2_IPCC_DisableTransmitChannel(IPCC, all_ch);
	LL_C1_IPCC_DisableReceiveChannel(IPCC, all_ch);
	LL_C2_IPCC_DisableReceiveChannel(IPCC, all_ch);
}

static void log_wireless_fw_info(void)
{
	WirelessFwInfo_t info;

	if (SHCI_GetWirelessFwInfo(&info) != SHCI_Success) {
		LOG_WRN("Could not read CPU2 wireless firmware info");
		return;
	}

	LOG_INF("CPU2 wireless FW v%u.%u.%u (stack type 0x%02x), FUS v%u.%u.%u",
		info.VersionMajor, info.VersionMinor, info.VersionSub,
		info.StackType,
		info.FusVersionMajor, info.FusVersionMinor, info.FusVersionSub);

	if (info.StackType != INFO_STACK_TYPE_THREAD_FTD &&
	    info.StackType != INFO_STACK_TYPE_THREAD_MTD) {
		LOG_WRN("Unexpected CPU2 stack type 0x%02x (expected Thread FW)",
			info.StackType);
	}
}

static int c2_boot_and_init_thread(bool first_boot)
{
	TL_MM_Config_t tl_mm_config;
	SHCI_TL_HciInitConf_t shci_init_config;
	SHCI_CmdStatus_t status;

	if (first_boot) {
		const struct device *const clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
		int err;

		err = clock_control_configure(clk, (clock_control_subsys_t)&rf_clk_cfg[1],
					      NULL);
		if (err < 0) {
			LOG_ERR("Failed to configure RF wakeup clock (%d)", err);
			return err;
		}

#if !STM32_HSI48_ENABLED
		LL_RCC_HSI48_Enable();
		while (!LL_RCC_HSI48_IsReady()) {
		}
#endif

		err = clock_control_on(clk, (clock_control_subsys_t)&rf_clk_cfg[0]);
		if (err < 0) {
			LOG_ERR("Failed to enable IPCC clock (%d)", err);
			return err;
		}

		IRQ_CONNECT(STM32_IPCC_RX_IRQ, STM32_IPCC_RX_IRQ_PRIO,
			    HW_IPCC_Rx_Handler, NULL, 0);
		IRQ_CONNECT(STM32_IPCC_TX_IRQ, STM32_IPCC_TX_IRQ_PRIO,
			    HW_IPCC_Tx_Handler, NULL, 0);
	}

	irq_disable(STM32_IPCC_RX_IRQ);
	irq_disable(STM32_IPCC_TX_IRQ);

	ipcc_clear_all_channels();

	k_sem_reset(&c2_ready_sem);
	k_sem_reset(&sys_cmd_rsp_sem);
	atomic_set(&c2_fus_running, 0);
	atomic_set(&shci_timed_out, 0);
	atomic_set(&notif_deferred, 0);
	atomic_set(&m0_reset_requested, 0);
	deferred_notif_pkt = NULL;

	/* Initialize mailbox reference table and enable IPCC IRQs */
	TL_Init();

	/* System channel initialization */
	shci_init_config.p_cmdbuffer = (uint8_t *)&SystemCmdBuffer;
	shci_init_config.StatusNotCallBack = syscmd_status_not;
	shci_init(sysevt_received, (void *)&shci_init_config);

	/* Memory manager channel initialization */
	memset(&tl_mm_config, 0, sizeof(tl_mm_config));
	tl_mm_config.p_SystemSpareEvtBuffer = SystemSpareEvtBuffer;
	tl_mm_config.p_AsynchEvtPool = EvtPool;
	tl_mm_config.AsynchEvtPoolSize = RCP_POOL_SIZE;
	TL_MM_Init(&tl_mm_config);

	/* Boot CPU2 */
	LL_C2_PWR_SetPowerMode(LL_PWR_MODE_SHUTDOWN);
	TL_Enable();

	if (k_sem_take(&c2_ready_sem, K_MSEC(C2_READY_TIMEOUT_MS)) != 0) {
		LOG_ERR("Timed out waiting for CPU2 ready event");
		return -ETIMEDOUT;
	}

	if (atomic_get(&c2_fus_running) != 0) {
		LOG_ERR("CPU2 booted FUS instead of Thread RCP wireless firmware");
		return -ENOEXEC;
	}

	/* Enable trace channel so any trace buffers from M0+ are cleanly recycled */
	TL_TRACES_Init();

	log_wireless_fw_info();

	/* Initialize Thread mailbox transport */
	ThreadConfigBuffer.p_ThreadOtCmdRspBuffer = (uint8_t *)&ThreadOtCmdBuffer;
	ThreadConfigBuffer.p_ThreadNotAckBuffer = (uint8_t *)ThreadNotifRspEvtBuffer;
	ThreadConfigBuffer.p_ThreadCliRspBuffer = (uint8_t *)&ThreadCliCmdBuffer;
	ThreadConfigBuffer.p_ThreadCliNotBuffer = (uint8_t *)&ThreadCliNotBuffer;
	TL_THREAD_Init(&ThreadConfigBuffer);

	/* Start Thread RCP stack on CPU2 */
	status = SHCI_C2_THREAD_Init();
	if (status != SHCI_Success) {
		LOG_ERR("SHCI_C2_THREAD_Init failed (0x%02x)", status);
		return -EIO;
	}

	/* Disable M0+ Thread debug traces for maximum Spinel robustness */
	SHCI_C2_DEBUG_TracesConfig_t traces_cfg = { 0 };
	SHCI_C2_DEBUG_Init_Cmd_Packet_t debug_cmd = {
		.Header = { { 0U, 0U, 0U } },
		.Param = {
			.pGpioConfig = NULL,
			.pTracesConfig = (uint8_t *)&traces_cfg,
			.pGeneralConfig = NULL,
			.GpioConfigSize = 0U,
			.TracesConfigSize = 0U,
			.GeneralConfigSize = 0U,
		},
	};
	(void)SHCI_C2_DEBUG_Init(&debug_cmd);

	atomic_set(&c2_ready, 1);
	LOG_INF("STM32WB M0+ Thread RCP initialized");

	return 0;
}

static void handle_m0_reset_request(void)
{
	int err = -EIO;

	LOG_INF("M0+ Thread RCP requested reset");

	k_mutex_lock(&c2_mutex, K_FOREVER);
	atomic_set(&c2_ready, 0);

	/* ACK the 'R' notification before issuing SHCI_C2_Reinit(). */
	TL_THREAD_SendAck();

	atomic_set(&shci_timed_out, 0);
	if (SHCI_C2_Reinit() == SHCI_Success && atomic_get(&shci_timed_out) == 0) {
		int waited_ms = 0;

		while (LL_PWR_IsActiveFlag_C2DS() == 0U &&
		       waited_ms < C2_DEEPSLEEP_TIMEOUT_MS) {
			k_msleep(1);
			waited_ms++;
		}

		if (LL_PWR_IsActiveFlag_C2DS() != 0U) {
			err = c2_boot_and_init_thread(false);
		} else {
			LOG_WRN("CPU2 did not enter deep sleep after SHCI_C2_Reinit");
			err = -ETIMEDOUT;
		}
	}

	k_mutex_unlock(&c2_mutex);

	if (err == 0) {
		LOG_INF("M0+ Thread RCP soft-restarted (USB/TCP preserved)");
		return;
	}

	LOG_WRN("Soft M0+ Thread RCP restart failed (%d)", err);

	if (IS_ENABLED(CONFIG_APP_THREAD_RCP_RESET_FALLBACK_REBOOT)) {
		LOG_WRN("Falling back to full MCU cold reboot");
		k_msleep(50);
		sys_reboot(SYS_REBOOT_COLD);
	}
}

/* --------------------------------------------------------------------------
 * Host TCP -> M0+ Spinel HDLC transfer
 * -------------------------------------------------------------------------- */

static int rcp_send_chunk_to_m0(const uint8_t *chunk, size_t len)
{
	int64_t deadline;
	int spins = 0;

	if (len == 0U || len > RCP_CLI_MAX_CHUNK_SIZE) {
		return -EINVAL;
	}

	k_mutex_lock(&c2_mutex, K_FOREVER);

	if (atomic_get(&c2_ready) == 0) {
		k_mutex_unlock(&c2_mutex);
		return -ENODEV;
	}

	deadline = k_uptime_get() + C2_CLI_TX_TIMEOUT_MS;
	while (LL_C1_IPCC_IsActiveFlag_CHx(IPCC, HW_IPCC_THREAD_CLI_CMD_CHANNEL) != 0U) {
		if (atomic_get(&session_closing) != 0) {
			k_mutex_unlock(&c2_mutex);
			return -EPIPE;
		}
		if (k_uptime_get() >= deadline) {
			LOG_WRN("Timed out waiting for IPCC CLI TX channel");
			k_mutex_unlock(&c2_mutex);
			return -ETIMEDOUT;
		}
		if (spins < 16) {
			spins++;
			k_yield();
		} else {
			k_msleep(1);
		}
	}

	memcpy(ThreadCliCmdBuffer.cmdserial.cmd.payload, chunk, len);
	ThreadCliCmdBuffer.cmdserial.cmd.plen = (uint8_t)len;
	ThreadCliCmdBuffer.cmdserial.cmd.cmdcode = 0x0U;

	/* Ensure SRAM2A writes are visible to M0+ before raising IPCC flag. */
	__DMB();
	TL_CLI_SendCmd();

	k_mutex_unlock(&c2_mutex);

	return 0;
}

static int rcp_send_tcp_bytes_to_m0(const uint8_t *buf, size_t len)
{
	size_t pos = 0;

	while (pos < len) {
		size_t start = pos;
		size_t chunk_len = 0;

		/*
		 * Split on closing HDLC flag (0x7E) when multiple frames arrive
		 * coalesced in a single TCP segment, and cap each IPCC transfer
		 * at RCP_CLI_MAX_CHUNK_SIZE (255 bytes).
		 */
		while (pos < len && chunk_len < RCP_CLI_MAX_CHUNK_SIZE) {
			uint8_t byte = buf[pos++];

			chunk_len++;
			if (byte == HDLC_FLAG_BYTE && chunk_len > 1U) {
				break;
			}
		}

		int err = rcp_send_chunk_to_m0(buf + start, chunk_len);

		if (err < 0) {
			return err;
		}
	}

	return 0;
}

/* --------------------------------------------------------------------------
 * M0+ -> Host TCP streaming & TCP server
 * -------------------------------------------------------------------------- */

static int tcp_send_all(int sock, const uint8_t *buf, size_t len)
{
	size_t offset = 0;

	while (offset < len) {
		if (atomic_get(&session_closing) != 0) {
			return -EPIPE;
		}

		ssize_t sent = zsock_send(sock, buf + offset, len - offset, 0);

		if (sent < 0) {
			if (errno == EINTR || errno == EAGAIN) {
				k_msleep(5);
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

static void drain_deferred_notif_into_ring(void)
{
	if (atomic_get(&notif_deferred) == 0) {
		return;
	}

	TL_EvtPacket_t *pkt_buf = deferred_notif_pkt;

	if (pkt_buf == NULL) {
		atomic_set(&notif_deferred, 0);
		TL_THREAD_SendAck();
		return;
	}

	const RCP_Packet_t *pkt =
		(const RCP_Packet_t *)pkt_buf->evtserial.evt.payload;
	uint32_t len = pkt->RCP_packetLength;

	if (len == 0U || len > RCP_PACKET_BUFFER_SIZE) {
		deferred_notif_pkt = NULL;
		atomic_set(&notif_deferred, 0);
		TL_THREAD_SendAck();
		return;
	}

	/*
	 * While notif_deferred == 1, IPCC CH3 RX is masked, so we are the sole
	 * producer writing to rcp_rx_ring until TL_THREAD_SendAck() re-enables it.
	 */
	if (ring_buf_space_get(&rcp_rx_ring) >= len) {
		(void)ring_buf_put(&rcp_rx_ring, pkt->RCP_packetPayload, len);
		deferred_notif_pkt = NULL;
		atomic_set(&notif_deferred, 0);
		TL_THREAD_SendAck();
	}
}

static void rcp_to_tcp_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static uint8_t tx_buf[RCP_TCP_TX_CHUNK_SIZE];

	while (true) {
		if (atomic_cas(&m0_reset_requested, 1, 0)) {
			handle_m0_reset_request();
			continue;
		}

		if (atomic_get(&session_closing) != 0) {
			if (atomic_cas(&notif_deferred, 1, 0)) {
				deferred_notif_pkt = NULL;
				TL_THREAD_SendAck();
			}
			if (atomic_cas(&session_closing_ack_needed, 1, 0)) {
				k_sem_give(&rcp_to_tcp_done_sem);
			}
			(void)k_sem_take(&rcp_rx_sem, K_MSEC(100));
			continue;
		}

		if (atomic_get(&client_active) == 0) {
			if (atomic_cas(&notif_deferred, 1, 0)) {
				deferred_notif_pkt = NULL;
				TL_THREAD_SendAck();
			}
			(void)k_sem_take(&rcp_rx_sem, K_MSEC(100));
			continue;
		}

		drain_deferred_notif_into_ring();

		uint32_t n = ring_buf_get(&rcp_rx_ring, tx_buf, sizeof(tx_buf));

		if (n == 0U) {
			(void)k_sem_take(&rcp_rx_sem, K_MSEC(100));
			continue;
		}

		/* Re-check deferred notification immediately after freeing ring space. */
		drain_deferred_notif_into_ring();

		int sock = active_client_sock;
		int err = tcp_send_all(sock, tx_buf, n);

		if (err < 0) {
			LOG_WRN("Thread RCP TCP send failed (%d); closing session", err);
			atomic_set(&session_closing, 1);
			(void)zsock_shutdown(sock, ZSOCK_SHUT_RDWR);
			continue;
		}

		status_led_activity();
	}
}

static int create_listen_socket(void)
{
	int sock;
	int opt = 1;
	struct net_sockaddr_in bind_addr;

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		LOG_ERR("Failed to create Thread RCP TCP socket (%d)", errno);
		return -errno;
	}

	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR,
			       &opt, sizeof(opt));

	memset(&bind_addr, 0, sizeof(bind_addr));
	bind_addr.sin_family = NET_AF_INET;
	bind_addr.sin_addr.s_addr = net_htonl(NET_INADDR_ANY);
	bind_addr.sin_port = net_htons(CONFIG_APP_THREAD_RCP_TCP_PORT);

	if (zsock_bind(sock, (struct net_sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		int err = -errno;

		LOG_ERR("Failed to bind Thread RCP TCP port %d (%d)",
			CONFIG_APP_THREAD_RCP_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	if (zsock_listen(sock, 1) < 0) {
		int err = -errno;

		LOG_ERR("Failed to listen on Thread RCP TCP port %d (%d)",
			CONFIG_APP_THREAD_RCP_TCP_PORT, -err);
		(void)zsock_close(sock);
		return err;
	}

	return sock;
}

static void handle_client_session(int client_sock)
{
	static uint8_t rx_buf[RCP_TCP_RX_CHUNK_SIZE];
	int nodelay = 1;
	unsigned int key;

	(void)zsock_setsockopt(client_sock, NET_IPPROTO_TCP, ZSOCK_TCP_NODELAY,
			       &nodelay, sizeof(nodelay));

	/* Reset ring buffer atomically with respect to IPCC RX ISR. */
	key = irq_lock();
	ring_buf_reset(&rcp_rx_ring);
	active_client_sock = client_sock;
	atomic_set(&session_closing_ack_needed, 0);
	atomic_set(&session_closing, 0);
	atomic_set(&client_active, 1);
	irq_unlock(key);

	status_led_service_set_connected(STATUS_LED_SVC_THREAD_RCP, true);
	k_sem_give(&rcp_rx_sem);

	while (atomic_get(&session_closing) == 0) {
		ssize_t n = zsock_recv(client_sock, rx_buf, sizeof(rx_buf), 0);

		if (n == 0) {
			LOG_INF("Thread RCP TCP client disconnected");
			break;
		}

		if (n < 0) {
			if (errno == EINTR || errno == EAGAIN) {
				continue;
			}
			LOG_WRN("Thread RCP TCP recv error (%d)", errno);
			break;
		}

		status_led_activity();

		int err = rcp_send_tcp_bytes_to_m0(rx_buf, (size_t)n);

		if (err < 0) {
			LOG_WRN("Failed forwarding Spinel bytes to M0+ (%d)", err);
			if (err == -EPIPE) {
				break;
			}
		}
	}

	k_sem_reset(&rcp_to_tcp_done_sem);
	atomic_set(&client_active, 0);
	atomic_set(&session_closing_ack_needed, 1);
	atomic_set(&session_closing, 1);
	(void)zsock_shutdown(client_sock, ZSOCK_SHUT_RDWR);
	k_sem_give(&rcp_rx_sem);

	/* Ensure rcp_to_tcp has stopped touching client_sock before closing it. */
	k_sem_take(&rcp_to_tcp_done_sem, K_FOREVER);

	(void)zsock_close(client_sock);
	active_client_sock = -1;
	status_led_service_set_connected(STATUS_LED_SVC_THREAD_RCP, false);
}

static void rcp_tcp_server_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int err;
	int listen_sock = -1;

	k_mutex_lock(&c2_mutex, K_FOREVER);
	err = c2_boot_and_init_thread(true);
	k_mutex_unlock(&c2_mutex);
	if (err != 0) {
		LOG_ERR("Thread RCP coprocessor startup failed (%d); port %d disabled",
			err, CONFIG_APP_THREAD_RCP_TCP_PORT);
		return;
	}

	while (listen_sock < 0) {
		listen_sock = create_listen_socket();
		if (listen_sock < 0) {
			k_msleep(500);
		}
	}

	LOG_INF("Thread RCP<->TCP gate listening on port %d",
		CONFIG_APP_THREAD_RCP_TCP_PORT);

	while (true) {
		struct net_sockaddr_in peer_addr;
		net_socklen_t peer_len = sizeof(peer_addr);

		int client_sock = zsock_accept(listen_sock,
					       (struct net_sockaddr *)&peer_addr,
					       &peer_len);
		if (client_sock < 0) {
			LOG_ERR("Thread RCP accept() failed (%d)", errno);
			k_msleep(100);
			continue;
		}

#if defined(CONFIG_LOG)
		char peer_str[NET_IPV4_ADDR_LEN];

		LOG_INF("Accepted Thread RCP TCP client %s:%u",
			net_addr_ntop(NET_AF_INET, &peer_addr.sin_addr,
				      peer_str, sizeof(peer_str)),
			net_ntohs(peer_addr.sin_port));
#endif

		handle_client_session(client_sock);
	}
}

int thread_rcp_gate_start(void)
{
	k_thread_create(&rcp_to_tcp_thread, rcp_to_tcp_stack,
			K_THREAD_STACK_SIZEOF(rcp_to_tcp_stack),
			rcp_to_tcp_entry, NULL, NULL, NULL,
			RCP_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&rcp_to_tcp_thread, "rcp_to_tcp");

	k_thread_create(&rcp_tcp_server_thread, rcp_tcp_server_stack,
			K_THREAD_STACK_SIZEOF(rcp_tcp_server_stack),
			rcp_tcp_server_entry, NULL, NULL, NULL,
			RCP_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&rcp_tcp_server_thread, "tcp_rcp_gate");

	return 0;
}

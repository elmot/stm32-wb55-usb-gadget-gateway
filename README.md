# STM32WB55 Cortex-M4 USB-Ethernet UART, Thread RCP & VL53L1X Gateway (Zephyr RTOS)

Zephyr RTOS (`v4.5.0`) firmware for the **STM32WB55RG Cortex-M4** (`nucleo_wb55rg`) that:

- Exposes a **USB CDC-NCM** virtual Ethernet gadget over the STM32WB55 Full-Speed USB device controller (`PA11`/`PA12`).
- Configures the USB Ethernet interface as a **DHCPv4 client** by default (`CONFIG_APP_NET_DHCPV4=y`), with optional static IPv4 fallback (`CONFIG_APP_NET_DHCPV4=n`).
- Exposes a full-duplex, interrupt-driven **UART <-> TCP bridge on port `4501`** connected to **`USART1`** (`PB6` TX / `PB7` RX at `460800 8N1`).
- Exposes a **Thread RCP (Spinel HDLC) <-> TCP gateway on port `4502`** talking to the STM32WB55 Cortex-M0+ coprocessor running **`stm32wb5x_Thread_RCP_fw.bin`** over IPCC/SRAM2A (the TCP equivalent of ST's `Thread_RCP` USB-UART example).
- Reads the **X-NUCLEO-53L1A1** shield's onboard **VL53L1X** Time-of-Flight ranging sensor at **4 Hz** (`CONFIG_APP_TOF_RATE_HZ`, configurable 1–20 Hz) over `I2C1` (`PB8`/`PB9`) and streams newline-delimited **JSON over TCP port `4503`**.
- Builds reproducibly inside Zephyr's official Docker image (`ghcr.io/zephyrproject-rtos/zephyr-build:v0.30.0`).

## Project Layout

```text
.
├── app/
│   ├── boards/
│   │   └── nucleo_wb55rg.overlay   # USB CDC-NCM, USART1 (460800) alias, X-NUCLEO-53L1A1 STMPE1600 expanders
│   ├── src/
│   │   ├── main.c                  # Application startup (independent service bring-up)
│   │   ├── status_led.c / .h       # Status LEDs (Green=net, Blue=services, Red=10m bridge inactivity)
│   │   ├── tcp_server.c / .h       # Shared TCP server: listen/accept, keepalive, timeouts
│   │   ├── usb_net.c / .h          # USB Device Next (CDC-NCM) + DHCPv4 client
│   │   ├── uart_tcp_gate.c / .h    # Interrupt-driven USART1 <-> TCP:4501 bridge
│   │   ├── thread_rcp_gate.c / .h  # M0+ IPCC/SRAM2A Thread RCP <-> TCP:4502 gateway
│   │   └── tof_tcp_gate.c / .h     # X-NUCLEO-53L1A1 VL53L1X -> NDJSON TCP:4503 streamer
│   ├── CMakeLists.txt
│   ├── Kconfig                     # Configurable ports, keepalive, RCP/ToF options, DHCP/static IP, USB IDs
│   ├── overlay-rtt.conf            # Optional SEGGER RTT debug logging overlay
│   ├── prj.conf                    # Default build configuration
│   └── west.yml                    # Minimal Zephyr v4.5.0 manifest (cmsis_6, hal_st, hal_stm32, segger)
├── scripts/
│   └── docker-build.sh             # Dockerized west init/build/menuconfig wrapper
```

## Prerequisites

- Docker with access to `/var/run/docker.sock` (or pass `DOCKER="sudo docker"`).
- Internet access on the first run to pull `ghcr.io/zephyrproject-rtos/zephyr-build:v0.30.0` and fetch Zephyr `v4.5.0` + `cmsis_6`, `hal_st`, `hal_stm32`, and `segger`.
- For TCP port `4502`, the STM32WB55 Cortex-M0+ wireless core must be flashed with ST's **`stm32wb5x_Thread_RCP_fw.bin`** coprocessor binary (and FUS).
- For TCP port `4503`, attach an **X-NUCLEO-53L1A1** shield to the Nucleo Arduino R3 headers.

## Building with Zephyr's Docker Image

```bash
# Fetch Zephyr v4.5.0 + STM32/ST modules (runs automatically on first build)
./scripts/docker-build.sh init

# Build default firmware (DHCPv4 client, UART:4501, Thread RCP:4502, VL53L1X JSON:4503)
./scripts/docker-build.sh build
```

Build outputs are generated in `build/zephyr/`:
- `build/zephyr/zephyr.elf`
- `build/zephyr/zephyr.hex`
- `build/zephyr/zephyr.bin`

### Alternative Build Configurations

```bash
# Build with SEGGER RTT debug logs (keeps USART1 dedicated to the bridge)
./scripts/docker-build.sh build-rtt

# Build with DHCPv4 disabled (uses static IPv4 from Kconfig)
./scripts/docker-build.sh build-static

# Interactive Kconfig (change TCP ports, keepalive, RCP/ToF options, DHCPv4/static IP, buffer sizes, USB IDs)
./scripts/docker-build.sh menuconfig

# Pristine rebuild
./scripts/docker-build.sh build -p always

# Override Docker command or image if needed
DOCKER="sudo docker" ./scripts/docker-build.sh build
ZEPHYR_DOCKER_IMAGE=ghcr.io/zephyrproject-rtos/zephyr-build:main ./scripts/docker-build.sh build
```

## Flashing to NUCLEO-WB55RG

Connect the **ST-LINK** USB port (`CN15`) and flash with your preferred tool, for example:

```bash
# Using STM32CubeProgrammer
STM32_Programmer_CLI -c port=SWD -w build/zephyr/zephyr.bin 0x08000000 -v -rst

# Or using stlink-tools
st-flash --reset write build/zephyr/zephyr.bin 0x08000000

# Or using OpenOCD
openocd -f board/st_nucleo_wb55.cfg -c "program build/zephyr/zephyr.elf verify reset exit"
```

## Status LEDs

All three LEDs are OFF during normal active operation; each LED lights up to indicate a condition requiring attention:

- **Green LED (`LD2` / `led1`, `PB0`)**: lit when USB Ethernet is down or no IPv4 address is assigned; turns off once link is up with an IPv4 address.
- **Blue LED (`LD1` / `led0`, `PB5`)**: lit when any enabled TCP service (port `4501`, `4502`, or `4503`) does not have a connected TCP client; turns off only when all enabled services are connected.
- **Red LED (`LD3` / `led2`, `PB1`)**: lit when no data activity has occurred on the UART (`4501`) or Thread RCP (`4502`) bridges for 10 minutes (`CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC`, default `600` s); turns off immediately on the next bridge traffic. **ToF streaming (`4503`) is intentionally excluded** so continuous sensor readings do not mask idle UART/Thread bridges.

## Using the USB Gadget Network

1. Connect the **STM32WB55 User USB** port (`CN1`) to your host (ensure jumper `JP1` is set appropriately for powering the board).
2. On Linux, the device enumerates via `cdc_ncm` as an Ethernet interface matching `remote-mac-address` (e.g. `enx02005e005301`).
3. Provide DHCPv4 to that interface from your host, e.g. via NetworkManager:
   ```bash
   nmcli connection add type ethernet ifname enx02005e005301 con-name stm32wb55-usb ipv4.method shared
   nmcli connection up stm32wb55-usb
   ```
   (NetworkManager starts a `dnsmasq` DHCP server on `10.42.0.1/24` and leases an IPv4 address to the STM32WB55 automatically.)
4. Find the leased IP address (e.g. `journalctl -u NetworkManager | grep -i dhcp` or `ip neigh show dev enx02005e005301`).

## TCP Session Behaviour

All three TCP services (`4501`, `4502`, `4503`) share `tcp_server.c` and follow the same session lifecycle:

- **Single client per port**: each port serves one active TCP client at a time with a listen backlog of `1`; additional connection attempts wait in the backlog until the active session closes.
- **Dead-peer detection (TCP keepalive)**: `SO_KEEPALIVE` is enabled on every accepted client socket with defaults `CONFIG_APP_TCP_KEEPALIVE_IDLE_SEC=10`, `CONFIG_APP_TCP_KEEPALIVE_INTVL_SEC=5`, and `CONFIG_APP_TCP_KEEPALIVE_CNT=3`. If the host disappears without closing the socket (USB unplug, host reboot/sleep), the stale connection is dropped after roughly `idle + intvl * cnt = 25 s`, freeing the port for reconnects.
- **Listen retry**: if creating, binding, or listening on a port fails, setup is retried with exponential backoff (`500 ms` up to `10 s`). Only the first failure and later changes of error code are logged.
- **Bounded teardown**: accepted sockets configure `SO_RCVTIMEO = 500 ms` and `SO_SNDTIMEO = 1 s`, and use `zsock_shutdown(..., ZSOCK_SHUT_RD)` during teardown so send/receive threads exit promptly even if the peer stops ACKing.
- **UART buffer handling across sessions**: when a client is not connected on port `4501`, incoming UART RX bytes are discarded at the ISR; when a new client connects, both the UART RX ring buffer and any leftover unsent UART TX bytes queued from the previous session are flushed.
- **Host -> Thread RCP drops**: on port `4502`, Spinel bytes from the host that cannot be delivered to the M0+ coprocessor (for example during an M0+ soft reset or IPCC timeout) are dropped and counted rather than tearing down the TCP session; Spinel HDLC framing resynchronizes on the next `0x7E` frame boundary, and drop totals are logged when the session closes (when `CONFIG_LOG=y`).

## Startup and Fault Isolation

All services (`usb_net_init`, `uart_tcp_gate_start`, `thread_rcp_gate_start`, and `tof_tcp_gate_start`) are initialized independently in `main()`. If any service fails to start, the error is logged (under `CONFIG_LOG=y`) and the remaining services continue running normally.

## Thread Priorities

The real-time bridge threads outrank the ToF sensor streamer so periodic I2C polling and JSON formatting cannot preempt UART or Thread RCP traffic:

- **UART (`4501`) and Thread RCP (`4502`) bridge threads**: `GATE_BRIDGE_THREAD_PRIORITY` (`K_PRIO_PREEMPT(7)`).
- **VL53L1X ToF streamer (`4503`)**: `GATE_TOF_THREAD_PRIORITY` (`K_PRIO_PREEMPT(8)`, lower priority).

## Security

There is **no authentication, authorization, or transport encryption** on ports `4501`, `4502`, or `4503`. Every listening socket binds to `INADDR_ANY` (`0.0.0.0`), and the device's only network interface is the point-to-point USB CDC-NCM Ethernet link to the host. Anyone able to reach the device's IP address has full access to all exposed ports—including port `4502`, which grants full control over the Thread radio coprocessor.

Do not bridge, route, or NAT-forward the USB Ethernet interface onto untrusted networks. If the host forwards packets between interfaces, enforce host firewall rules restricting access to the USB interface and ports `4501`–`4503`.

## UART<->TCP Bridge (Port `4501`)

Connect to `USART1` (`PB6` TX / `PB7` RX, `460800 8N1`) over TCP port `4501`:

```bash
nc <device-ip> 4501
# or expose as a local PTY:
socat -d -d pty,raw,echo=0 tcp:<device-ip>:4501,nodelay
```

At `460800` baud (~46 KB/s), the default 4 KB RX ring buffer (`CONFIG_APP_UART_RX_RING_BUF_SIZE=4096`) absorbs roughly `89 ms` of UART traffic if TCP transmission stalls; any overflow bytes are counted and logged at session end (when `CONFIG_LOG=y`).

`USART1` runs with its 8-byte hardware FIFO enabled (`fifo-enable` in the overlay), which tolerates about `170 us` of interrupt latency. Hardware overruns (`ORE`) are cleared in the ISR and counted, and the count is logged at session end. Without that clearing, an overrun would keep the USART interrupt firing forever.

## Thread RCP Coprocessor Gateway (Port `4502`)

TCP port `4502` carries the raw **Spinel HDLC** byte stream to/from the STM32WB55 Cortex-M0+ Thread RCP (`stm32wb5x_Thread_RCP_fw.bin`) over IPCC channels 4/5 and SRAM2A (`0x20030000`), matching ST's `Thread_RCP` protocol:

- **Host -> M0+**: splits coalesced TCP segments on Spinel HDLC closing `0x7E` frame boundaries (max 255 bytes per IPCC transfer) and waits for IPCC CH5 clearance before sending each chunk.
- **M0+ -> Host**: buffers incoming RCP packets in a 2048-byte ring buffer (`CONFIG_APP_THREAD_RCP_RX_RING_BUF_SIZE`) with lossless IPCC ACK backpressure when full, and flushes over TCP with `TCP_NODELAY`.
- **M0+ reset requests (`'R'`)**: handled with a CPU2-only soft reinit (`SHCI_C2_Reinit`) so USB Ethernet and port `4501` stay up, falling back to a cold MCU reboot if CPU2 reinit fails (`CONFIG_APP_THREAD_RCP_RESET_FALLBACK_REBOOT=y`).

### Connecting `otbr-agent` / `ot-daemon`

Expose TCP port `4502` as a local PTY with `socat`:

```bash
socat -d -d pty,link=/tmp/ttyThreadRCP,raw,echo=0 tcp:<device-ip>:4502,nodelay
```

Then point `otbr-agent` (or `ot-daemon`) at the PTY:

```bash
otbr-agent -I wpan0 "spinel+hdlc+uart:///tmp/ttyThreadRCP"
```

Or launch `socat` directly from OpenThread's `spinel+hdlc+forkpty` URI:

```bash
otbr-agent -I wpan0 "spinel+hdlc+forkpty:///usr/bin/socat?forkpty-arg=STDIO&forkpty-arg=TCP:<device-ip>:4502,nodelay"
```

## X-NUCLEO-53L1A1 VL53L1X JSON Stream (Port `4503`)

TCP port `4503` streams newline-delimited JSON (**NDJSON**) readings from the onboard center **VL53L1X** Time-of-Flight sensor (`0x29` on `I2C1`, reset/enabled via `STMPE1600@0x42` pin `15`, with optional left/right satellite `XSHUT` pins on `STMPE1600@0x43` held low):

- Runs in hardware-timed autonomous continuous mode at **`4 Hz`** (`250 ms` inter-measurement period, `50 ms` timing budget, Long distance mode — all configurable via Kconfig `CONFIG_APP_TOF_*`).
- Starts ranging when a TCP client connects and stops ranging on disconnect to save power and VCSEL lifetime.
- **Slow readers are disconnected**: readings are never queued. If the client stops reading and a JSON line cannot be sent within `SO_SNDTIMEO` (`1 s`), the session is closed and the port goes back to accepting connections. Clients must read the stream continuously (just reconnect if you need to pause).
- If the sensor is missing or fails, the stream sends `{"ts_ms":...,"error":"<code>"}` lines (`sensor_unavailable`, `start_failed`, `read_timeout`, `read_failed`) and retries every 0.5–1 s, without closing the session.

### Reading the JSON Stream

```bash
nc <device-ip> 4503
```

Example NDJSON output (one line per reading):

```json
{"ts_ms":12450,"distance_mm":412,"status":0,"valid":true,"signal_mcps":14.28,"ambient_mcps":0.12,"spads":196}
```

Fields:
- `ts_ms`: device uptime in milliseconds
- `distance_mm`: measured distance in millimeters
- `status`: VL53L1X `RangeStatus` code (`0` = valid, `1` = sigma fail, `2` = signal fail, `4` = out of bounds, `7` = wraparound fail)
- `valid`: `true` when `status == 0`
- `signal_mcps`: return signal rate in MCPS (megacounts per second)
- `ambient_mcps`: ambient light rate in MCPS
- `spads`: effective return SPAD count

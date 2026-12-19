# STM32WB55RG 3x USB CDC-ACM Gateway (Zephyr v4.5.0)

Zephyr firmware for the **ST NUCLEO-WB55RG** (STM32WB55RG Cortex-M4) that exposes **three independent USB CDC-ACM virtual UARTs** over the onboard `USB_USER` port (no TCP/network stack):

1. **Virtual UART 1 (`/dev/ttyACM0`, `"Thread RCP"`)**: bridges the STM32WB55 Cortex-M0+ **Thread Radio Co-Processor (RCP)** (`stm32wb5x_Thread_RCP_fw.bin`) over IPCC/SRAM2 shared memory as a raw **Spinel HDLC** byte stream (directly usable by `otbr-agent` / `ot-daemon`).
2. **Virtual UART 2 (`/dev/ttyACM1`, `"USART1 Bridge"`)**: full-duplex, interrupt-driven **USB <-> physical `USART1`** (`PB6` TX / `PB7` RX) bridge with **dynamic baud rate and line-coding** propagation from the USB host (initial default `115200 8N1`).
3. **Virtual UART 3 (`/dev/ttyACM2`, `"VL53L1X ToF"`)**: reads the **X-NUCLEO-53L1A1** shield's onboard **VL53L1X** Time-of-Flight ranging sensor at **4 Hz** (`CONFIG_APP_TOF_RATE_HZ`, configurable 1–20 Hz) over `I2C1` (`PB8`/`PB9`) and streams newline-delimited **JSON (NDJSON)**.

All three virtual UARTs operate independently — if the ToF sensor UART (or any other port) is disconnected or the shield is absent, the other gateways continue running without blocking.

## Project Structure

```
.
├── app/
│   ├── boards/
│   │   └── nucleo_wb55rg.overlay   # 3x USB CDC-ACM, USART1 (FIFO + 115200 default), X-NUCLEO-53L1A1 expanders
│   ├── src/
│   │   ├── main.c                  # Independent service startup & composite USB bring-up
│   │   ├── status_led.c / .h       # Blue (UART 1 conn), Green (UART 3 conn), Red (UART 1 10-min inactivity)
│   │   ├── usb_cdc.c / .h          # Composite USB Device Next 3x CDC-ACM manager (DTR + line coding)
│   │   ├── thread_rcp_gate.c / .h  # Virtual UART 1: Cortex-M0+ Thread RCP <-> USB CDC-ACM (IPCC/SRAM2)
│   │   ├── uart_usb_gate.c / .h    # Virtual UART 2: USB CDC-ACM <-> physical USART1 (dynamic baud)
│   │   └── tof_usb_gate.c / .h     # Virtual UART 3: X-NUCLEO-53L1A1 VL53L1X -> NDJSON streamer
│   ├── CMakeLists.txt
│   ├── Kconfig                     # Configurable USB IDs, ring buffers, RCP/ToF options, LED timeout
│   ├── prj.conf                    # Default build (3x CDC-ACM, no networking, USART1 console disabled)
│   ├── overlay-rtt.conf            # Optional SEGGER RTT debug logging overlay
│   └── west.yml                    # Zephyr v4.5.0 + hal_stm32 + hal_st + cmsis_6 manifest
└── scripts/
    └── docker-build.sh             # Dockerized west init/build/menuconfig wrapper
```

## Hardware Requirements

- **NUCLEO-WB55RG** board with **ST-LINK** (for flashing/power) and **USB_USER** (`CN1`, Micro-USB) connected to the host.
- **Cortex-M0+ Thread RCP firmware**: `stm32wb5x_Thread_RCP_fw.bin` must be pre-flashed onto CPU2 (see [Pre-flashing the Thread RCP Firmware](#pre-flashing-the-thread-rcp-firmware)).
- **ToF shield**: for Virtual UART 3, attach an **X-NUCLEO-53L1A1** shield to the Nucleo Arduino R3 headers.

## Pre-flashing the Thread RCP Firmware

Before using Virtual UART 1 (Thread RCP), STMicroelectronics' **OpenThread Radio Co-Processor (RCP)** wireless coprocessor firmware (`stm32wb5x_Thread_RCP_fw.bin`) **must be pre-flashed** onto the STM32WB55 Cortex-M0+ core (CPU2). This repository builds only the Cortex-M4 Zephyr application firmware.

Pre-flashing requires:
- **STM32CubeProgrammer** (to interact with the STM32WB Firmware Upgrade Service / FUS).
- **`stm32wb5x_Thread_RCP_fw.bin`** from the official **STM32CubeWB** MCU Package (`Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/`).

Due to STMicroelectronics licensing restrictions, `stm32wb5x_Thread_RCP_fw.bin` is not bundled in this repository. Because the FUS upgrade and wireless stack flashing sequence is sensitive to the board's existing FUS version, target flash address, and option bytes, please refer directly to the official STMicroelectronics documentation for exact instructions:
- `Release_Notes.html` inside the STM32CubeWB `STM32WB_Copro_Wireless_Binaries/STM32WB5x/` directory (lists required FUS version, start addresses, and flashing steps)
- **AN5185** — *ST firmware upgrade services for STM32WB Series*
- **UM2237** — *STM32CubeProgrammer software description*
- [STM32WB FUS Wiki](https://wiki.st.com/stm32mcu/wiki/Connectivity:STM32WB_FUS)

## Building with Docker

```bash
# First-time setup: initialize west workspace & fetch Zephyr v4.5.0 (~1.5 GB)
./scripts/docker-build.sh init

# Build default firmware (3x USB CDC-ACM: Thread RCP, USART1 bridge, VL53L1X ToF)
./scripts/docker-build.sh build

# Build with SEGGER RTT debug logging (keeps USART1 free for Virtual UART 2)
./scripts/docker-build.sh build-rtt

# Interactive Kconfig (change USB IDs, ring buffer sizes, RCP/ToF options, inactivity timeout)
./scripts/docker-build.sh menuconfig
```

Artifacts are written to `build/zephyr/zephyr.{elf,hex,bin}`. Flash via `STM32_Programmer_CLI`, `openocd`, `st-flash`, or by copying `zephyr.bin` to the ST-LINK mass-storage drive (`NODE_WB55RG`).

## Status LEDs

All three onboard Nucleo LEDs are **OFF when healthy** and light up to indicate attention/fault conditions:

- **Blue LED (`LD1` / `led0`, `PB5`)**: **ON** when **Virtual UART 1** (Thread RCP) is not connected (`DTR = 0` or USB unplugged/suspended); turns OFF when connected.
- **Green LED (`LD2` / `led1`, `PB0`)**: **ON** when **Virtual UART 3** (VL53L1X ToF sensor) is not connected (`DTR = 0` or USB unplugged/suspended); turns OFF when connected.
- **Red LED (`LD3` / `led2`, `PB1`)**: **ON** when no traffic has occurred on **Virtual UART 1** (Thread RCP) for 10 minutes (`CONFIG_APP_STATUS_LED_INACTIVITY_TIMEOUT_SEC`, default `600` s); turns OFF immediately on the next Virtual UART 1 traffic.

## Virtual UART 1 — Thread RCP Gateway (`/dev/ttyACM0`)

Carries the raw **Spinel HDLC** byte stream to/from the STM32WB55 Cortex-M0+ Thread RCP (`stm32wb5x_Thread_RCP_fw.bin`) over IPCC channels 3/5 and SRAM2A (`0x20030000`):

- **Host -> M0+**: splits coalesced USB transfers on Spinel HDLC closing `0x7E` frame boundaries (max 255 bytes per IPCC transfer) and waits for IPCC CH5 clearance before sending each chunk.
- **M0+ -> Host**: buffers incoming RCP packets in a 2048-byte ring buffer (`CONFIG_APP_THREAD_RCP_RX_RING_BUF_SIZE`) with lossless IPCC ACK backpressure when full. While Virtual UART 1 is disconnected (`DTR = 0`), M0+ notifications are ACKed immediately so CPU2 never stalls.
- **M0+ reset requests (`'R'`)**: handled with a CPU2-only soft reinit (`SHCI_C2_Reinit`) so USB stays up, falling back to a cold MCU reboot if CPU2 reinit fails (`CONFIG_APP_THREAD_RCP_RESET_FALLBACK_REBOOT=y`).

Point `otbr-agent` (or `ot-daemon`) directly at Virtual UART 1:

```bash
otbr-agent -I wpan0 "spinel+hdlc+uart:///dev/ttyACM0"
```

## Virtual UART 2 — USB <-> Physical USART1 Bridge (`/dev/ttyACM1`)

Bridges USB Virtual UART 2 directly to physical `USART1` (`PB6` TX / `PB7` RX):

- **Dynamic line coding**: whenever the host configures baud rate, data bits, parity, or stop bits on `/dev/ttyACM1` (`SET_LINE_CODING`), those settings are applied immediately to physical `USART1` (hardware flow control is kept off since `PB6`/`PB7` have no RTS/CTS). Boot default is `115200 8N1`.
- **Hardware FIFO & overrun recovery**: `USART1` runs with its 8-byte hardware FIFO enabled (`fifo-enable`), and `ORE`/error flags are cleared and counted in the ISR on every pass.
- **4 KB RX/TX ring buffers**: `CONFIG_APP_UART_RX_RING_BUF_SIZE=4096` and `CONFIG_APP_UART_TX_RING_BUF_SIZE=4096` absorb bursts without blocking. Stale buffers are flushed when Virtual UART 2 connects.

```bash
picocom -b 115200 /dev/ttyACM1
```

## Virtual UART 3 — X-NUCLEO-53L1A1 VL53L1X JSON Stream (`/dev/ttyACM2`)

Streams newline-delimited JSON (**NDJSON**) readings from the onboard center **VL53L1X** Time-of-Flight sensor (`0x29` on `I2C1`, reset/enabled via `STMPE1600@0x42` pin `15`, with optional left/right satellite `XSHUT` pins on `STMPE1600@0x43` held low):

- Runs in hardware-timed autonomous continuous mode at **`4 Hz`** (`250 ms` inter-measurement period, `50 ms` timing budget, Long distance mode — all configurable via `CONFIG_APP_TOF_*`).
- Starts ranging when Virtual UART 3 connects (`DTR = 1`) and stops ranging on disconnect to save power and VCSEL lifetime.
- **Non-blocking**: readings are never allowed to stall other ports. If the host stops reading without closing the port and the 512-byte TX ring fills up, new JSON lines are dropped cleanly (never partial lines).
- If the sensor is missing or fails, the stream emits `{"ts_ms":...,"error":"<code>"}` lines (`sensor_unavailable`, `start_failed`, `read_timeout`, `read_failed`) and retries every 0.5–1 s.

```bash
cat /dev/ttyACM2
```

Example NDJSON output:

```json
{"ts_ms":12450,"distance_mm":412,"status":0,"valid":true,"signal_mcps":14.28,"ambient_mcps":0.12,"spads":196}
```

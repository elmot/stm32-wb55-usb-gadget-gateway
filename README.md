# STM32WB55 Cortex-M4 USB-Ethernet UART<->TCP Gateway (Zephyr RTOS)

Zephyr RTOS (`v4.5.0`) firmware for the **STM32WB55RG Cortex-M4** (`nucleo_wb55rg`) that:

- Exposes a **USB CDC-NCM** virtual Ethernet gadget over the STM32WB55 Full-Speed USB device controller (`PA11`/`PA12`).
- Configures the USB Ethernet interface as a **DHCPv4 client** by default (`CONFIG_APP_NET_DHCPV4=y`), with optional static IPv4 fallback (`CONFIG_APP_NET_DHCPV4=n`).
- Exposes a full-duplex, interrupt-driven **UART <-> TCP bridge on port `4501`** connected to **`USART1`** (`PB6` TX / `PB7` RX at `115200 8N1`).
- Builds reproducibly inside Zephyr's official Docker image (`ghcr.io/zephyrproject-rtos/zephyr-build:v0.30.0`).

## Project Layout

```text
.
├── app/
│   ├── boards/
│   │   └── nucleo_wb55rg.overlay   # USB CDC-NCM node + dedicated USART1 alias
│   ├── src/
│   │   ├── main.c                  # Application startup
│   │   ├── usb_net.c / .h          # USB Device Next (CDC-NCM) + DHCPv4 client
│   │   └── uart_tcp_gate.c / .h    # Interrupt-driven USART1 <-> TCP:4501 bridge
│   ├── CMakeLists.txt
│   ├── Kconfig                     # Configurable port, DHCP/static IP, USB IDs, buffers
│   ├── overlay-rtt.conf            # Optional SEGGER RTT debug logging overlay
│   ├── prj.conf                    # Default build configuration
│   └── west.yml                    # Minimal Zephyr v4.5.0 manifest (cmsis_6, hal_stm32, segger)
├── scripts/
│   └── docker-build.sh             # Dockerized west init/build/menuconfig wrapper
```

## Prerequisites

- Docker with access to `/var/run/docker.sock` (or pass `DOCKER="sudo docker"`).
- Internet access on the first run to pull `ghcr.io/zephyrproject-rtos/zephyr-build:v0.30.0` and fetch Zephyr `v4.5.0` + `cmsis_6`, `hal_stm32`, and `segger`.

## Building with Zephyr's Docker Image

```bash
# Fetch Zephyr v4.5.0 + STM32 modules (runs automatically on first build)
./scripts/docker-build.sh init

# Build default firmware (DHCPv4 client enabled, USART1 <-> TCP port 4501)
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

# Interactive Kconfig (change TCP port, DHCPv4/static IP, buffer sizes, USB VID/PID)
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

## Using the USB Gadget Network & UART<->TCP Gate

1. Connect the **STM32WB55 User USB** port (`CN1`) to your host (ensure jumper `JP1` is set appropriately for powering the board).
2. On Linux, the device enumerates via `cdc_ncm` as an Ethernet interface matching `remote-mac-address` (e.g. `enx02005e005301`).
3. Provide DHCPv4 to that interface from your host, e.g. via NetworkManager:
   ```bash
   nmcli connection add type ethernet ifname enx02005e005301 con-name stm32wb55-usb ipv4.method shared
   nmcli connection up stm32wb55-usb
   ```
   (NetworkManager starts a `dnsmasq` DHCP server on `10.42.0.1/24` and leases an IPv4 address to the STM32WB55 automatically.)
4. Find the leased IP address (e.g. `journalctl -u NetworkManager | grep -i dhcp` or `ip neigh show dev enx02005e005301`).
   - **Red LED (`LD3` / `led2`)**: lit when USB Ethernet is down or no IPv4 address is assigned; turns off once link is up with an IPv4 address.
   - **Blue LED (`LD1` / `led0`)**: lit when no TCP client is connected to port `4501`; turns off while a client is connected.
   - **Green LED (`LD2` / `led1`)**: blinks on UART <-> TCP traffic in either direction.
5. Connect to the UART<->TCP bridge on port `4501`:
   ```bash
   nc <device-ip> 4501
   # or with socat for a raw local PTY:
   socat -d -d pty,raw,echo=0 tcp:<device-ip>:4501
   ```
6. Any bytes sent over TCP port `4501` are transmitted out `USART1` (`PB6`, 115200 8N1), and bytes received on `USART1` (`PB7`) are forwarded back over TCP with `TCP_NODELAY` enabled.

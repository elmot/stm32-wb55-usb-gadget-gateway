#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

ZEPHYR_DOCKER_IMAGE="${ZEPHYR_DOCKER_IMAGE:-ghcr.io/zephyrproject-rtos/zephyr-build:v0.30.0}"
BOARD="${BOARD:-nucleo_wb55rg}"
BUILD_DIR="${BUILD_DIR:-build}"
DOCKER="${DOCKER:-docker}"

# Allow passing multi-word DOCKER commands such as DOCKER="sudo docker"
read -r -a DOCKER_CMD <<< "${DOCKER}"

check_docker() {
	if ! "${DOCKER_CMD[@]}" info >/dev/null 2>&1; then
		echo "Error: cannot talk to Docker daemon via '${DOCKER}'." >&2
		echo "Check that the Docker daemon is running and your user has access to /var/run/docker.sock," >&2
		echo "or run with DOCKER=\"sudo docker\"." >&2
		exit 1
	fi
}

run_in_container() {
	local tty_flags=()
	if [[ -t 0 && -t 1 ]]; then
		tty_flags=(-it)
	fi

	"${DOCKER_CMD[@]}" run --rm "${tty_flags[@]}" \
		--entrypoint "" \
		-u "$(id -u):$(id -g)" \
		-e HOME=/tmp \
		-e XDG_CACHE_HOME=/tmp/.cache \
		-e GIT_CONFIG_COUNT=1 \
		-e GIT_CONFIG_KEY_0=safe.directory \
		-e GIT_CONFIG_VALUE_0="*" \
		-v "${ROOT_DIR}:/workdir" \
		-w /workdir \
		"${ZEPHYR_DOCKER_IMAGE}" \
		bash -c '
			if [[ -z "${ZEPHYR_SDK_INSTALL_DIR:-}" ]]; then
				if [[ -n "${ZSDK_VERSION:-}" && -d "/opt/toolchains/zephyr-sdk-${ZSDK_VERSION}" ]]; then
					export ZEPHYR_SDK_INSTALL_DIR="/opt/toolchains/zephyr-sdk-${ZSDK_VERSION}"
				else
					for d in /opt/toolchains/zephyr-sdk-*; do
						if [[ -d "$d" ]]; then
							export ZEPHYR_SDK_INSTALL_DIR="$d"
							break
						fi
					done
				fi
			fi
			exec "$@"
		' _ "$@"
}

ensure_workspace() {
	if [[ ! -d "${ROOT_DIR}/.west" || ! -d "${ROOT_DIR}/zephyr" || ! -d "${ROOT_DIR}/modules/hal/st" ]]; then
		cmd_init
	fi
}

cmd_init() {
	check_docker
	echo "Initializing Zephyr workspace using ${ZEPHYR_DOCKER_IMAGE}..."
	run_in_container bash -lc '
		set -euo pipefail
		if [[ ! -d .west ]]; then
			west init -l app
		fi
		west update --narrow -o=--depth=1
		west zephyr-export
	'
}

cmd_build() {
	check_docker
	ensure_workspace
	echo "Building firmware for board=${BOARD} in ${BUILD_DIR}/..."
	run_in_container west build -b "${BOARD}" -d "${BUILD_DIR}" app "$@"
	echo "Build artifacts:"
	echo "  ${ROOT_DIR}/${BUILD_DIR}/zephyr/zephyr.elf"
	echo "  ${ROOT_DIR}/${BUILD_DIR}/zephyr/zephyr.hex"
	echo "  ${ROOT_DIR}/${BUILD_DIR}/zephyr/zephyr.bin"
}

cmd_build_rtt() {
	check_docker
	ensure_workspace
	echo "Building firmware with SEGGER RTT logging for board=${BOARD}..."
	run_in_container west build -p auto -b "${BOARD}" -d "${BUILD_DIR}" app -- \
		-DEXTRA_CONF_FILE=overlay-rtt.conf "$@"
}

cmd_build_static() {
	check_docker
	ensure_workspace
	echo "Building firmware with static IPv4 (DHCPv4 disabled) for board=${BOARD}..."
	run_in_container west build -p auto -b "${BOARD}" -d "${BUILD_DIR}" app -- \
		-DCONFIG_APP_NET_DHCPV4=n "$@"
}

cmd_menuconfig() {
	check_docker
	ensure_workspace
	if [[ ! -f "${ROOT_DIR}/${BUILD_DIR}/CMakeCache.txt" ]]; then
		cmd_build
	fi
	run_in_container west build -d "${BUILD_DIR}" -t menuconfig
}

cmd_clean() {
	rm -rf "${ROOT_DIR}/${BUILD_DIR}"
	echo "Removed ${ROOT_DIR}/${BUILD_DIR}"
}

cmd_shell() {
	check_docker
	run_in_container bash
}

usage() {
	cat <<EOF
Usage: $0 <command> [args...]

Commands:
  init                 Initialize west workspace and fetch Zephyr v4.5.0 + STM32 modules
  build [west args]    Build firmware (default: DHCPv4 client, USART1 <-> TCP:4501)
  build-rtt [args]     Build firmware with SEGGER RTT debug logging enabled
  build-static [args]  Build firmware with DHCPv4 disabled (static IPv4 fallback)
  menuconfig           Run interactive Kconfig menuconfig inside Docker
  clean                Remove build directory (${BUILD_DIR})
  shell                Open an interactive shell inside the Zephyr Docker image

Environment variables:
  ZEPHYR_DOCKER_IMAGE  Docker image (default: ${ZEPHYR_DOCKER_IMAGE})
  BOARD                Zephyr board target (default: ${BOARD})
  BUILD_DIR            Build output directory (default: ${BUILD_DIR})
  DOCKER               Docker command (default: ${DOCKER})
EOF
}

case "${1:-build}" in
	init)
		shift || true
		cmd_init "$@"
		;;
	build)
		shift || true
		cmd_build "$@"
		;;
	build-rtt)
		shift || true
		cmd_build_rtt "$@"
		;;
	build-static)
		shift || true
		cmd_build_static "$@"
		;;
	menuconfig)
		shift || true
		cmd_menuconfig "$@"
		;;
	clean)
		cmd_clean
		;;
	shell)
		cmd_shell
		;;
	-h|--help|help)
		usage
		;;
	*)
		echo "Unknown command: $1" >&2
		usage >&2
		exit 1
		;;
esac

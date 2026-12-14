cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(stm32wb55_gateway)

target_sources(app PRIVATE
    src/main.c
    src/status_led.c
    src/tcp_server.c
    src/usb_net.c
    src/uart_tcp_gate.c
)

if(CONFIG_APP_THREAD_RCP_GATE)
    set(STM32WB_HCI_DIR "${ZEPHYR_HAL_STM32_MODULE_DIR}/lib/stm32wb/hci")

    target_include_directories(app PRIVATE "${STM32WB_HCI_DIR}")
    target_compile_definitions(app PRIVATE THREAD_WB)
    target_sources(app PRIVATE
        src/thread_rcp_gate.c
        "${STM32WB_HCI_DIR}/hw_ipcc.c"
        "${STM32WB_HCI_DIR}/shci.c"
        "${STM32WB_HCI_DIR}/shci_tl.c"
        "${STM32WB_HCI_DIR}/shci_tl_if.c"
        "${STM32WB_HCI_DIR}/stm_list.c"
        "${STM32WB_HCI_DIR}/tl_mbox.c"
    )

    zephyr_linker_sources(SECTIONS "${ZEPHYR_BASE}/soc/st/stm32/stm32wbx/ipm.ld")
endif()

if(CONFIG_APP_TOF_TCP_GATE)
    set(VL53L1X_API_DIR "${ZEPHYR_HAL_ST_MODULE_DIR}/sensor/vl53l1x/api/core")

    target_include_directories(app PRIVATE
        "${VL53L1X_API_DIR}/inc"
        "${ZEPHYR_BASE}/drivers/sensor/st/vl53l1x"
    )
    target_sources(app PRIVATE
        src/tof_tcp_gate.c
        "${VL53L1X_API_DIR}/src/vl53l1_api.c"
        "${VL53L1X_API_DIR}/src/vl53l1_api_calibration.c"
        "${VL53L1X_API_DIR}/src/vl53l1_wait.c"
        "${VL53L1X_API_DIR}/src/vl53l1_core.c"
        "${VL53L1X_API_DIR}/src/vl53l1_api_core.c"
        "${VL53L1X_API_DIR}/src/vl53l1_api_preset_modes.c"
        "${VL53L1X_API_DIR}/src/vl53l1_core_support.c"
        "${VL53L1X_API_DIR}/src/vl53l1_register_funcs.c"
    )
endif()

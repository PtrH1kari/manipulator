cmake_minimum_required(VERSION 3.13)

# PICO_SDK_PATH must point at your pico-sdk checkout
include(pico_sdk_import.cmake)
project(parol_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(parol_pico
    main.c
    tmc5160.c
    ../core/motion.c
    ../core/protocol.c
)

target_compile_definitions(parol_pico PRIVATE
    PICO_BUILD=1
    PICO_STDIO_DEFAULT_CRLF=0                  # send '\n' as-is
    PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=0   # don't wait for the host at boot
    USBD_PRODUCT="PAROL-Pico"                  # lets the Pi find the port by name
)
target_compile_options(parol_pico PRIVATE -Wall -Wextra)

target_link_libraries(parol_pico pico_stdlib pico_multicore hardware_spi hardware_watchdog)
pico_enable_stdio_usb(parol_pico 1)
pico_enable_stdio_uart(parol_pico 0)
pico_add_extra_outputs(parol_pico)   # produces parol_pico.uf2

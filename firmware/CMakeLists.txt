# Gemini - 12/30/26
cmake_minimum_required(VERSION 3.13)

set(PICO_PLATFORM rp2350)
set(PICO_BOARD waveshare_core2350b)

include(pico_sdk_import.cmake)

project(hp7901a_emulator C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# Clone https://github.com/carlk3/no-OS-FatFS-SD-SDIO-SPI-RPi-Pico into firmware/lib/
# add_subdirectory(lib/no-OS-FatFS-SD-SDIO-SPI-RPi-Pico/src build_fatfs)

add_executable(hp7901a_emulator
    main.c
    sd_storage.c
)

target_compile_definitions(hp7901a_emulator PRIVATE
    PICO_RP2350A=0
)

pico_generate_pio_header(hp7901a_emulator ${CMAKE_CURRENT_LIST_DIR}/hp7901a.pio)

target_link_libraries(hp7901a_emulator PRIVATE
    pico_stdlib
    pico_multicore
    hardware_pio
    hardware_dma
    hardware_irq
    hardware_clocks
    # no-OS-FatFS-SD-SDIO-SPI-RPi-Pico
)

pico_enable_stdio_usb(hp7901a_emulator 1)
pico_enable_stdio_uart(hp7901a_emulator 0)

pico_add_extra_outputs(hp7901a_emulator)

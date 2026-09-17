# Build file for the XPA125B amplifier firmware for the N2ADR HL2 I/O board.
#
# Prerequisites (already satisfied on this machine):
#   * Pico SDK at $PICO_SDK_PATH   (this machine: /home/jesse/pico-sdk)
#   * arm-none-eabi-gcc + cmake
#
# Build:
#   export PICO_SDK_PATH=/home/jesse/pico-sdk
#   mkdir -p build && cd build && cmake .. && make
# Output: build/main.uf2  (drag onto the Pico in BOOTSEL mode to flash)

cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)
project(HL2IOBoard_xpa125b C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(main
	main.c
	../n2adr_lib/configure_pins.c
	../n2adr_lib/led_flasher.c
	../n2adr_lib/i2c_slave_handler.c
	../n2adr_lib/ft817_band_volts.c
	../n2adr_lib/icom_ah4.c
	../n2adr_lib/frequency_code.c
	../n2adr_lib/fcode2bcode.c)
pico_enable_stdio_usb(main 1)
pico_add_extra_outputs(main)
target_link_libraries(main
	pico_stdlib
	hardware_i2c
	hardware_pwm
	hardware_adc
	pico_i2c_slave)

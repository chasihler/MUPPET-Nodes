
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards)
set(PICO_BOARD waveshare_rp2350_touch_lcd_4.3b CACHE STRING "Board type")
set(PICO_PLATFORM rp2350 CACHE STRING "Pico SDK platform")

cmake_minimum_required(VERSION 3.12)

if (DEFINED TARGET_PATH AND DEFINED SOURCE_FILE)
        execute_process(
            COMMAND bash -c "if [ ! -f \"${TARGET_PATH}\" ]; then cp \"${SOURCE_FILE}\" \"${TARGET_PATH}\"; fi"
            RESULT_VARIABLE copy_result
        )
endif()

# Pull in SDK (must be before project)
include(pico_sdk_import.cmake)
# include(pico_extras_import_optional.cmake)

project(pico_examples C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

if (PICO_SDK_VERSION_STRING VERSION_LESS "2.1.0")
    message(FATAL_ERROR "Raspberry Pi Pico SDK version 2.1.0 (or later) required. Your version is ${PICO_SDK_VERSION_STRING}")
endif()

# set(PICO_EXAMPLES_PATH ${PROJECT_SOURCE_DIR})

# If you want debug output from USB (pass -DPICO_STDIO_USB=1) this ensures you don't lose any debug output while USB is set up
# if (NOT DEFINED PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS)
#     set(PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS 3000)
# endif()

# Initialize the SDK
pico_sdk_init()

add_compile_definitions(
    PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64
)

add_compile_options(
        -Wall
        -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
        -Wno-unused-function # we have some for the docs that aren't called
        )
if (CMAKE_C_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wno-maybe-uninitialized)
endif()

# Hardware-specific examples in subdirectories:
add_subdirectory(libraries)
add_subdirectory(examples)
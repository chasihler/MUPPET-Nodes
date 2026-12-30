set(WAVESHARE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../RP2350-Touch-LCD-4.3B-Demo")

add_executable(node6_hmi
    node6_hmi_prototype.cpp
    panel_can.c
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port/lv_port_disp.c"
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port/lv_port_indev.c"
)

target_include_directories(node6_hmi PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../muppet_core"
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port"
)

target_link_libraries(node6_hmi
    pico_stdlib
    psramlib
    bsp
    lvgl
)

target_compile_definitions(node6_hmi PRIVATE PICO_EMBED_XIP_SETUP=1)

pico_enable_stdio_usb(node6_hmi 1)
pico_enable_stdio_uart(node6_hmi 0)
pico_add_extra_outputs(node6_hmi)

add_executable(node6_touch_test
    node6_touch_test.cpp
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port/lv_port_disp.c"
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port/lv_port_indev.c"
)

target_include_directories(node6_touch_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../muppet_core"
    "${WAVESHARE_ROOT}/examples/lvgl/lv_port"
)

target_link_libraries(node6_touch_test
    pico_stdlib
    psramlib
    bsp
    lvgl
)

target_compile_definitions(node6_touch_test PRIVATE PICO_EMBED_XIP_SETUP=1)

pico_enable_stdio_usb(node6_touch_test 1)
pico_enable_stdio_uart(node6_touch_test 0)
pico_add_extra_outputs(node6_touch_test)
if(DEFINED MUPPET_FW_CODE)
    target_compile_definitions(node6_hmi PRIVATE MUPPET_FW_CODE=${MUPPET_FW_CODE})
endif()

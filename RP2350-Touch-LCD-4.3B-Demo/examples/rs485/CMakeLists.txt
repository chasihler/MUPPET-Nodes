if (TARGET tinyusb_device)
    add_executable(rs485
            rs485.c
            )

    # pull in common dependencies
    target_link_libraries(rs485 
        pico_stdlib
        bsp)

    # enable usb output, disable uart output
    pico_enable_stdio_usb(rs485 1)
    pico_enable_stdio_uart(rs485 0)

    # create map/bin/hex/uf2 file etc.
    pico_add_extra_outputs(rs485)

    # add url via pico_set_program_url
    # example_auto_set_url(rs485)
elseif(PICO_ON_DEVICE)
    message("Skipping rs485 because TinyUSB submodule is not initialized in the SDK")
endif()

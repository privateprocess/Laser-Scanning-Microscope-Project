# Add executable. Default name is the project name, version 0.1
add_executable(firmware
    main.cpp
)
# Each subdirectory adds its own sources to the firmware target.
add_subdirectory(drivers)
add_subdirectory(io)
add_subdirectory(motion)
add_subdirectory(scan)

pico_set_program_name(firmware "firmware")
pico_set_program_version(firmware "0.1")

# Emit firmware.elf/.uf2/.bin/.hex into build/ rather than build/src/, which is
# where the Pico VS Code extension looks for the debug target.
# (pico_add_uf2_output keys off ARCHIVE_OUTPUT_DIRECTORY, not RUNTIME_.)
set_target_properties(firmware PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)

# Generate PIO header
pico_generate_pio_header(firmware ${CMAKE_CURRENT_LIST_DIR}/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(firmware 0)
pico_enable_stdio_usb(firmware 1)

# Add the standard library to the build
target_link_libraries(firmware
    pico_stdlib           # stdio, sleep, time utilities
    pico_multicore        # multicore_launch_core1, FIFO
    hardware_spi          # spi_init, spi_write_blocking, …
    hardware_dma          # dma_claim_unused_channel, dma_channel_configure, …
    hardware_irq          # irq_set_exclusive_handler
    hardware_timer        # add_repeating_timer_us
    hardware_clocks       # clock_get_hz
    hardware_gpio         # gpio_set_function, gpio_put, …
    m                     # libm
)

# Add the standard include files to the build
target_include_directories(firmware PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(firmware)
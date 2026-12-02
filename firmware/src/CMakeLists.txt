# Hardware drivers, shared by the firmware and the bring-up examples. An
# INTERFACE library (Pico SDK style): its sources compile into each executable.
set(MICROSCOPE_DRIVER_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/drivers/MCP3208.cpp
    ${CMAKE_CURRENT_LIST_DIR}/drivers/MCP4922.cpp
    ${CMAKE_CURRENT_LIST_DIR}/drivers/TMC2209.cpp
)
add_library(microscope_drivers INTERFACE)
target_sources(microscope_drivers INTERFACE ${MICROSCOPE_DRIVER_SOURCES})
target_include_directories(microscope_drivers INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(microscope_drivers INTERFACE pico_stdlib hardware_spi hardware_gpio)
# Our warnings apply to our sources only; the SDK sources are not -Wpedantic clean.
set_source_files_properties(${MICROSCOPE_DRIVER_SOURCES}
    PROPERTIES COMPILE_OPTIONS "${MICROSCOPE_WARNINGS}")

# Main microscope firmware.
add_executable(firmware
    main.cpp
    io/commands.cpp
    motion/conversions.cpp
    motion/motion_controller.cpp
    scan/scan.cpp
    servo/focus_servo.cpp
)
target_link_libraries(firmware PRIVATE microscope_drivers pico_multicore pico_sync hardware_sync)
set_source_files_properties(main.cpp io/commands.cpp motion/conversions.cpp
    motion/motion_controller.cpp scan/scan.cpp servo/focus_servo.cpp
    PROPERTIES COMPILE_OPTIONS "${MICROSCOPE_WARNINGS}")

pico_set_program_name(firmware "firmware")
pico_set_program_version(firmware "0.1")

# USB CDC stdio only.
pico_enable_stdio_uart(firmware 0)
pico_enable_stdio_usb(firmware 1)

# Emit firmware.elf/.uf2 into build/ rather than build/src/: the Pico VS Code
# extension looks there for the debug target. (pico_add_uf2_output follows
# ARCHIVE_OUTPUT_DIRECTORY, not RUNTIME_OUTPUT_DIRECTORY.)
set_target_properties(firmware PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)
pico_add_extra_outputs(firmware)

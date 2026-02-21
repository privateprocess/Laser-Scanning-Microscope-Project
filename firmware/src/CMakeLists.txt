# Add executable. Default name is the project name, version 0.1
add_executable(firmware
    main.cpp
    hardware/MT6835_encoder.cpp
    hardware/TMC2209_motor_driver.cpp
    hardware/voice_coil_motor.cpp
    motion_control/kinematic_model.cpp
    motion_control/motion_controller.cpp
)

pico_set_program_name(firmware "firmware")
pico_set_program_version(firmware "0.1")

# Generate PIO header
pico_generate_pio_header(firmware ${CMAKE_CURRENT_LIST_DIR}/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(firmware 0)
pico_enable_stdio_usb(firmware 1)

# Add the standard library to the build
target_link_libraries(firmware
    pico_stdlib
    hardware_pio
)

# Add the standard include files to the build
target_include_directories(firmware PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(firmware)
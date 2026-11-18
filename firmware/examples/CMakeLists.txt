# Standalone hardware bring-up programs; see examples/README.md.
get_target_property(driver_sources microscope_drivers INTERFACE_SOURCES)
foreach(example dac_sine stepper_serial)
    add_executable(${example} ${example}.cpp)
    target_link_libraries(${example} PRIVATE microscope_drivers)
    pico_enable_stdio_uart(${example} 0)
    pico_enable_stdio_usb(${example} 1)
    pico_add_extra_outputs(${example})
endforeach()
set_source_files_properties(dac_sine.cpp stepper_serial.cpp ${driver_sources}
    PROPERTIES COMPILE_OPTIONS "${MICROSCOPE_WARNINGS}")

target_sources(firmware PRIVATE ${CMAKE_CURRENT_LIST_DIR}/scan.cpp)
target_link_libraries(firmware pico_sync)

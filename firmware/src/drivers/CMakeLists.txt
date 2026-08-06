# Hardware driver sources, compiled into the firmware executable.
# Add each driver here as it is implemented.
target_sources(firmware PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/MCP3208.cpp
    ${CMAKE_CURRENT_LIST_DIR}/MCP4922.cpp
    ${CMAKE_CURRENT_LIST_DIR}/TMC2209.cpp
)

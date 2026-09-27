cmake_minimum_required(VERSION 3.13)
project(scan_host_tests LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
add_executable(scan_test scan_test.cpp
    ../src/motion/conversions.cpp ../src/motion/motion_controller.cpp ../src/io/commands.cpp ../src/scan/scan.cpp ../src/drivers/TMC2209.cpp
    ../src/drivers/MCP4922.cpp ../src/drivers/MCP3208.cpp)
target_include_directories(scan_test PRIVATE fakes ../src)
target_compile_options(scan_test PRIVATE -Wall -Wextra -Wpedantic -Werror -UNDEBUG)
add_test(NAME scan_test COMMAND scan_test)

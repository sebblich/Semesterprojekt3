cmake_minimum_required(VERSION 3.14)
project(webserver_modultest CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Threads REQUIRED)

# Webserveren bruger cpp-httplib: én fil, third_party/httplib.h
if(NOT EXISTS "${CMAKE_SOURCE_DIR}/third_party/httplib.h")
  message(FATAL_ERROR "third_party/httplib.h mangler (hent den fra github.com/yhirose/cpp-httplib)")
endif()

add_library(core
  src/frame_parser.cpp src/messages.cpp src/odometry.cpp src/ticks.cpp
  src/vehicle_state.cpp src/pipeline.cpp src/route_logger.cpp src/simulator.cpp
  src/api_router.cpp src/http_server.cpp src/serial_port.cpp)
target_include_directories(core PUBLIC third_party)
target_include_directories(core PUBLIC src)
target_include_directories(core PUBLIC include)
target_compile_options(core PRIVATE -Wall -Wextra)
target_link_libraries(core PUBLIC Threads::Threads)

# Testene bruger en lille egen testheader (tests/minitest.hpp), så der ikke skal hentes noget
enable_testing()
add_executable(unit_tests
  tests/test_main.cpp tests/test_frame_parser.cpp tests/test_messages.cpp
  tests/test_odometry.cpp tests/test_ticks.cpp
  tests/test_state_and_log.cpp tests/test_integration.cpp tests/test_http.cpp tests/test_commands_and_route.cpp)
target_link_libraries(unit_tests core)
add_test(NAME unit_tests COMMAND unit_tests)

# Webserver med simulator: ./build/sim_server og åbn http://localhost:8080
add_executable(sim_server src/sim_server.cpp)
target_link_libraries(sim_server core)

# Real server: telemetry from the UART. ./build/uart_server
add_executable(uart_server src/uart_server.cpp)
target_link_libraries(uart_server core)

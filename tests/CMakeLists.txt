# Host (PC) tests for the parts of JAWBONE that do not touch hardware.
#
#   cmake -S tests -B build-tests
#   cmake --build build-tests
#   ctest --test-dir build-tests --output-on-failure
#
# Separate from the firmware build: no Pico SDK needed.
#
# sim/ runs the real scheduler, GPS, transmit and utility code against simulated time and a
# simulated GPS: about 2 hours of flight per scenario, 11 scenarios, in under a second.
# SIM_VERBOSE=1 shows the firmware's own printf output.
cmake_minimum_required(VERSION 3.13)
project(jawbone_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

option(JAWBONE_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" ON)
if(JAWBONE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all
                      -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
add_compile_options(-Wall -Wextra -Werror)

set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
enable_testing()

add_executable(test_nmea test_nmea.c ${ROOT}/nmea.c)
target_include_directories(test_nmea PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME nmea COMMAND test_nmea)

add_executable(test_settings_store test_settings_store.c ${ROOT}/settings_store.c)
target_include_directories(test_settings_store PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME settings_store COMMAND test_settings_store)

add_executable(test_geofence_smoke test_geofence_smoke.c ${ROOT}/geofence/geofence.c
                                   ${ROOT}/geofence/geofence_regions.c)
target_include_directories(test_geofence_smoke PRIVATE ${ROOT}/geofence ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME geofence_smoke COMMAND test_geofence_smoke)

add_executable(test_slot_timing test_slot_timing.c ${ROOT}/slot_timing.c)
target_include_directories(test_slot_timing PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME slot_timing COMMAND test_slot_timing)

add_executable(test_boot_cause test_boot_cause.c ${ROOT}/boot_cause.c)
target_include_directories(test_boot_cause PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME boot_cause COMMAND test_boot_cause)

add_executable(test_datalog_store test_datalog_store.c ${ROOT}/datalog_store.c)
target_include_directories(test_datalog_store PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME datalog_store COMMAND test_datalog_store)

add_executable(test_console_key test_console_key.c ${ROOT}/console_key.c)
target_include_directories(test_console_key PRIVATE ${ROOT} ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME console_key COMMAND test_console_key)

# Scheduler simulation (real firmware files, simulated clock and GPS).
add_subdirectory(sim)

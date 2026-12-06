# Scheduler simulation: JAWBONE's real scheduler, GPS, transmit and utility code, compiled
# for the PC against simulated time and a simulated GPS (see sim.h). Built twice: with the
# GPS switched off while waiting for the slot (this branch's default) and stock.
set(FW ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(FW_SOURCES
    ${FW}/WSPRbeacon.c ${FW}/GPStime.c ${FW}/nmea.c ${FW}/slot_timing.c ${FW}/TxChannel.c
    ${FW}/utilities.c ${FW}/geofence/geofence.c ${FW}/geofence/geofence_regions.c)
# Firmware files are compiled as they are; the strict warning flags are for test code.
set_source_files_properties(${FW_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")

function(add_scheduler_sim name gps_off)
  add_executable(${name} test_scheduler_sim.c sim.c glue.c ${FW_SOURCES})
  target_include_directories(${name} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/fake_sdk ${CMAKE_CURRENT_SOURCE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/.. ${FW} ${FW}/geofence)
  # Night mode is off in the firmware until a real cutoff is chosen. A stand-in of 32 F here
  # exercises the night-mode path and the battery-mode-only sleep.
  target_compile_definitions(${name} PRIVATE GPS_OFF_WHILE_WAITING=${gps_off}
                             LOW_CUTOFF_TEMP_FOR_SLEEP=32)
  target_link_options(${name} PRIVATE -Wl,--wrap=wspr_encode)
  target_link_libraries(${name} PRIVATE m)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

add_scheduler_sim(test_scheduler_sim 1)
add_scheduler_sim(test_scheduler_sim_stock 0)

# The resolved timing and frame settings in --outcomes, including the pairing key.
include("${CMAKE_CURRENT_LIST_DIR}/timing_rows.cmake")

# The default advance is written resolved: 0 wideband, 48 at 500 Hz; an explicit --advance 48 at
# 500 Hz writes the same lines; a lock error is written as given, 0 by default.
timing_run(wide_default --rung 5 --snr-db 30)
timing_run(narrow_default --rung 5 --snr-db 30 --geometry narrow)
timing_run(narrow_48 --rung 5 --snr-db 30 --geometry narrow --advance 48)
timing_run(wide_late --rung 5 --snr-db 30 --lock-error 8)
fields(a wide_default 6)
fields(b narrow_default 6)
fields(c wide_default 7)
fields(d wide_late 7)
if(NOT a STREQUAL "0;0" OR NOT b STREQUAL "48;48" OR NOT c STREQUAL "0;0" OR NOT d STREQUAL "8;8")
  message(FATAL_ERROR "timing columns: wide advance ${a}, 500 Hz advance ${b}, lock ${c} / ${d}")
endif()
if(NOT narrow_default STREQUAL narrow_48)
  message(FATAL_ERROR "--advance 48 at 500 Hz writes other lines than the default:\n"
                      "${narrow_default}\n${narrow_48}")
endif()
# Production aliases keep the same pairing key. An extension changes the grid and the key.
timing_run(same --rung 5 --snr-db 30 --cp 96 --clock-ppm 0)
timing_run(longer --rung 5 --snr-db 30 --cp 128)
timing_run(combined --rung 5 --snr-db 30 --frame-cells 648 --clock-ppm -50 --cp 120)
fields(name longer 1)
fields(advance longer 6)
fields(both combined 1)
if(NOT same STREQUAL wide_default OR NOT name STREQUAL "wide/cp128;wide/cp128"
   OR NOT advance STREQUAL "16;16"
   OR NOT both STREQUAL "wide/648/cp120/ppm-50;wide/648/cp120/ppm-50")
  message(FATAL_ERROR "prefix or clock aliases production: ${name} ${advance} ${both}")
endif()

# The FFT window used by the receiver, checked by the resulting decode decisions.
include("${CMAKE_CURRENT_LIST_DIR}/timing_rows.cmake")

# The column is the grid's own window: at 500 Hz a lock 48 samples late decodes at the default
# advance (48) and not at 4 (64QAM R3/4, AWGN 17 dB: 200/200 against 0/200 in the 200-frame
# sweep from seed 1001).
set(late --rung 13 --snr-db 17 --geometry narrow --fading awgn --seed 1001 --lock-error 48)
timing_run(late_default ${late})
timing_run(late_4 ${late} --advance 4)
fields(e late_default 13)
fields(f late_4 13)
if(NOT e STREQUAL "1;1" OR NOT f STREQUAL "0;0")
  message(FATAL_ERROR "48 samples late at 500 Hz: decoded ${e} at the default, ${f} at advance 4")
endif()
# A slow card leaves the FFT late on a nominal grid. The opposite sign opens into the CP.
# Open at the body with the design delay as CP so the slow card has no late margin.
set(clock --rung 13 --fading awgn --snr-db 17 --seed 1001 --noise residual --cp 96 --advance 0)
timing_run(slow ${clock} --clock-ppm -200)
timing_run(fast ${clock} --clock-ppm 200)
fields(lost slow 13)
fields(kept fast 13)
if(NOT lost STREQUAL "0;0" OR NOT kept STREQUAL "1;1")
  message(FATAL_ERROR "nominal grid under clock error: slow ${lost}, fast ${kept}")
endif()

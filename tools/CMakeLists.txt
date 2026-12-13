# Measurement harnesses on the modem's own modules (docs/design/tools.md): no private decoder.

add_executable(frame_probe frame_probe/capture.cpp frame_probe/main.cpp frame_probe/plan.cpp
                           frame_probe/report.cpp frame_probe/simulate.cpp)
target_include_directories(frame_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(frame_probe PRIVATE ultra_audio ultra_rx ultra_sim ultra_tx)
ultra_apply_standards(frame_probe)

# The probe end to end: its frames through the simulated air at 10 dB, every one decoded, and back
# through a WAV file, and a raw .f32, to `read`.
add_test(NAME frame_probe_sim COMMAND frame_probe sim --snr-db 10 --repeats 1 --require-all 1
                                      --out ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.wav)
add_test(NAME frame_probe_read COMMAND frame_probe read --repeats 1 --require-all 1
                                       --in ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.wav)
set_tests_properties(frame_probe_sim PROPERTIES FIXTURES_SETUP frame_probe_capture)
set_tests_properties(frame_probe_read PROPERTIES FIXTURES_REQUIRED frame_probe_capture)
add_test(NAME frame_probe_sim_f32 COMMAND frame_probe sim --snr-db 10 --repeats 1 --require-all 1
                                          --out ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.f32)
# A capture it cannot write fails the run, naming the file, for both formats.
foreach(format IN ITEMS wav f32)
  add_test(NAME frame_probe_sim_unwritable_${format}
           COMMAND frame_probe sim --snr-db 10 --repeats 1
                   --out ${CMAKE_CURRENT_BINARY_DIR}/no_such_dir/capture.${format})
  set_tests_properties(frame_probe_sim_unwritable_${format} PROPERTIES WILL_FAIL TRUE)
endforeach()
add_test(NAME frame_probe_read_f32 COMMAND frame_probe read --repeats 1 --require-all 1
                                           --in ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.f32)
set_tests_properties(frame_probe_sim_f32 PROPERTIES FIXTURES_SETUP frame_probe_capture_f32)
set_tests_properties(frame_probe_read_f32 PROPERTIES FIXTURES_REQUIRED frame_probe_capture_f32)

# The OFDM data frame's FER through the modem's own OFDM receiver (the M4 gate's measurement).
add_executable(ofdm_fer ofdm_fer/frame.cpp ofdm_fer/main.cpp)
target_include_directories(ofdm_fer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ofdm_fer PRIVATE ultra_fec ultra_phy ultra_sim)
ultra_apply_standards(ofdm_fer)
# Smoke: QPSK R1/2 at 12 dB Es/N0 on ITU Good decodes every one of 8 frames over two jobs, and a
# rung that is not OFDM is refused (exit 2).
add_test(NAME ofdm_fer_smoke COMMAND ofdm_fer --rung 5 --snr-db 12 --fading good --frames 8
                                     --jobs 2 --require-fer 0.01)
add_test(NAME ofdm_fer_refuses_a_robust_rung COMMAND ofdm_fer --rung 1 --snr-db 12)
# A pilot spacing of 1 is refused (every cell a pilot); 0 (the geometry's own), 2 and 32 run.
add_test(NAME ofdm_fer_refuses_pilot_spacing_1 COMMAND ofdm_fer --rung 5 --snr-db 30 --frames 1
                                               --pilot-spacing 1)
add_test(NAME ofdm_fer_refuses_an_unknown_noise COMMAND ofdm_fer --rung 5 --snr-db 12
                                                   --noise measured)
add_test(NAME ofdm_fer_refuses_a_reversed_filter COMMAND ofdm_fer --rung 5 --snr-db 12
                                                     --if-filter 2700,300)
add_test(NAME ofdm_fer_refuses_a_filter_to_0_hz COMMAND ofdm_fer --rung 5 --snr-db 12
                                                    --if-filter 0,2700)
add_test(NAME ofdm_fer_refuses_a_filter_narrower_than_its_skirts
         COMMAND ofdm_fer --rung 5 --snr-db 12 --if-filter 1250,1300)
add_test(NAME ofdm_fer_refuses_a_filter_past_nyquist COMMAND ofdm_fer --rung 5 --snr-db 12
                                                         --if-filter 300,23990)
add_test(NAME ofdm_fer_refuses_an_snr_past_its_range COMMAND ofdm_fer --rung 5 --snr-db 500)
# Every refusal is the command line's (exit 2, the usage line), not a failure inside a run.
set_tests_properties(ofdm_fer_refuses_a_robust_rung ofdm_fer_refuses_pilot_spacing_1
                     ofdm_fer_refuses_an_unknown_noise ofdm_fer_refuses_a_reversed_filter
                     ofdm_fer_refuses_a_filter_to_0_hz
                     ofdm_fer_refuses_a_filter_narrower_than_its_skirts
                     ofdm_fer_refuses_a_filter_past_nyquist ofdm_fer_refuses_an_snr_past_its_range
                     PROPERTIES PASS_REGULAR_EXPRESSION "usage: ofdm_fer" TIMEOUT 10)
# The frame's own LTS noise reading decodes the smoke's frames too.
add_test(NAME ofdm_fer_read_noise COMMAND ofdm_fer --rung 5 --snr-db 12 --fading good --frames 8
                                          --jobs 2 --noise read --require-fer 0.01)
foreach(d IN ITEMS 0 2 32)
  add_test(NAME ofdm_fer_pilot_spacing_${d} COMMAND ofdm_fer --rung 5 --snr-db 30 --frames 1
                                                    --pilot-spacing ${d} --require-fer 0.5)
endforeach()
# The d a row reports: the geometry's own (phy::pilotSpacing) without --pilot-spacing, 8 wideband
# (64QAM R3/4) and 6 at 500 Hz (QPSK R1/2), and an explicit 5 when given.
foreach(case IN ITEMS wide:13:0:8 narrow:5:0:6 wide:5:5:5)
  string(REPLACE ":" ";" fields ${case})
  list(GET fields 0 geometry)
  list(GET fields 1 rung)
  list(GET fields 2 asked)
  list(GET fields 3 d)
  add_test(NAME ofdm_fer_reports_d_${geometry}_${rung}_${asked}
           COMMAND ofdm_fer --rung ${rung} --snr-db 30 --frames 1 --geometry ${geometry}
                    --pilot-spacing ${asked})
  set_tests_properties(ofdm_fer_reports_d_${geometry}_${rung}_${asked} PROPERTIES
                       PASS_REGULAR_EXPRESSION "\\| design \\| ${d} \\|")
endforeach()

# The tone ACK through the modem's own receiver: FER over the window, and noise's false acceptances.
add_executable(ack_probe ack_probe/main.cpp ack_probe/options.cpp ack_probe/self_test.cpp
                         ack_probe/study.cpp ack_probe/trial.cpp)
target_include_directories(ack_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ack_probe PRIVATE ultra_rx ultra_sim ultra_wire)
ultra_apply_standards(ack_probe)
# Smoke: four ACKs at 0 dB on Good all decode, over two jobs; the noise mode runs; and a misspelled
# option and noise given an SNR are refused (exit 2).
add_test(NAME ack_probe_fer COMMAND ack_probe fer --snr-db 0 --fading good --trials 4 --jobs 2
                                    --require-all 1)
add_test(NAME ack_probe_noise COMMAND ack_probe noise --trials 4 --jobs 2)
add_test(NAME ack_probe_self_test COMMAND ack_probe self-test)
add_test(NAME ack_probe_rejects_unknown COMMAND ack_probe fer --snr-db 0 --trails 4)
add_test(NAME ack_probe_rejects_noise_snr COMMAND ack_probe noise --snr-db 0)
set_tests_properties(ack_probe_rejects_unknown ack_probe_rejects_noise_snr PROPERTIES WILL_FAIL TRUE)

# The M2 gate: two whole stations CONNECT over the simulated air (docs/design/tools.md).
add_executable(connect_sweep connect_sweep/main.cpp connect_sweep/row.cpp connect_sweep/truth.cpp
                             connect_sweep/row_self_test.cpp connect_sweep/run.cpp)
target_include_directories(connect_sweep PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(connect_sweep PRIVATE ultra_engine ultra_sim)
ultra_apply_standards(connect_sweep)
# Its corners in CI, one seed each: the gate's AWGN floor, and Good with a dial offset, a clock
# offset and VOX radios. A run that does not connect at both ends fails.
add_test(NAME connect_sweep_awgn COMMAND connect_sweep --snr-db -12 --seeds 1 --require 1)
add_test(NAME connect_sweep_good_vox
         COMMAND connect_sweep --snr-db -8 --fading good --dial-hz 7.3 --clock-ppm 100 --vox 1
                 --seeds 1 --require 1)
# The row logic and the parsing; three command lines that must exit 2 (an SNR list of one empty
# item with a requirement, a misspelled option, --require-judged 2); the AWGN cell with its timeout
# just before the connection (16.7 s), which must exit 3; and the Good cell under the sign-off's
# --require-judged 1, which one seed's few frames cannot meet: exit 3.
add_test(NAME connect_sweep_self_test COMMAND connect_sweep --self-test)
function(connect_sweep_exits name status)
  string(REPLACE ";" "\\;" args "${ARGN}")
  add_test(NAME ${name}
           COMMAND ${CMAKE_COMMAND} -DEXPECT=${status} -DCOMMAND=$<TARGET_FILE:connect_sweep>\;${args}
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/connect_sweep/expect_exit.cmake)
endfunction()
connect_sweep_exits(connect_sweep_rejects_empty_snr 2 --snr-db , --require 1)
connect_sweep_exits(connect_sweep_rejects_unknown_option 2 --snr-db -12 --seeds 1 --requre 1)
connect_sweep_exits(connect_sweep_rejects_judged_two 2 --snr-db -12 --seeds 1 --require-judged 2)
# --vox is 0 or 1, and a clock offset the cards' resamplers cannot run is refused.
connect_sweep_exits(connect_sweep_rejects_vox_2 2 --snr-db -12 --seeds 1 --vox 2)
connect_sweep_exits(connect_sweep_rejects_vox_half 2 --snr-db -12 --seeds 1 --vox 0.5)
connect_sweep_exits(connect_sweep_rejects_vox_negative 2 --snr-db -12 --seeds 1 --vox -1)
connect_sweep_exits(connect_sweep_rejects_clock 2 --snr-db -12 --seeds 1 --clock-ppm 19900)
connect_sweep_exits(connect_sweep_rejects_clock_negative 2 --snr-db -12 --seeds 1 --clock-ppm -19900)
connect_sweep_exits(connect_sweep_timeout_counts 3 --snr-db -12 --seeds 1 --timeout-s 16.5 --require 1)
connect_sweep_exits(connect_sweep_good_unjudged 3 --snr-db -8 --fading good --seeds 1 --require 1
                    --require-judged 1)

# station_live: one station on a real sound card. CI has no card: it checks the command line.
add_executable(station_live station_live/main.cpp station_live/plan.cpp station_live/self_test.cpp)
target_include_directories(station_live PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(station_live PRIVATE ultra_audio ultra_engine)
ultra_apply_standards(station_live)
add_test(NAME station_live_self_test COMMAND station_live --self-test)

# Measurement harnesses on the modem's own modules (docs/design/tools.md): no private decoder.

add_executable(frame_probe frame_probe/capture.cpp frame_probe/main.cpp frame_probe/match.cpp
                           frame_probe/plan.cpp frame_probe/report.cpp frame_probe/self_test.cpp
                           frame_probe/simulate.cpp)
target_include_directories(frame_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(frame_probe PRIVATE ultra_audio ultra_rx ultra_sim ultra_tx)
ultra_apply_standards(frame_probe)

# Placing the chirps found against the frames played: one to one, a tie never broken by vote order.
add_test(NAME frame_probe_self_test COMMAND frame_probe self-test)
# The probe end to end: its frames through the simulated air at 10 dB, every one decoded, and back
# through a WAV file, and a raw .f32, to `read`.
add_test(NAME frame_probe_sim COMMAND frame_probe sim --snr-db 10 --repeats 1 --require-all 1
                                      --out ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.wav)
add_test(NAME frame_probe_read COMMAND frame_probe read --repeats 1 --require-all 1
                                       --in ${CMAKE_CURRENT_BINARY_DIR}/frame_probe_capture.wav)
set_tests_properties(frame_probe_sim PROPERTIES FIXTURES_SETUP frame_probe_capture)
# A level where nothing decodes prints no reading: never a 0 and its "error" against the truth.
add_test(NAME frame_probe_nothing_decoded COMMAND frame_probe sim --snr-db -40 --dial-hz 0
                                                 --repeats 1)
set_tests_properties(frame_probe_nothing_decoded PROPERTIES
  PASS_REGULAR_EXPRESSION "channel SNR: true -40.00 dB, no decoded frame.*dial offset: true 0.000 Hz, no decoded frame"
  FAIL_REGULAR_EXPRESSION "error [+-]")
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
add_executable(ofdm_fer ofdm_fer/decode.cpp ofdm_fer/frame.cpp ofdm_fer/genie.cpp ofdm_fer/measure.cpp ofdm_fer/outcomes.cpp
                        ofdm_fer/plan.cpp ofdm_fer/recording.cpp ofdm_fer/self_test.cpp
                        ofdm_fer/main.cpp)
target_include_directories(ofdm_fer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ofdm_fer PRIVATE sweep_common ultra_fec ultra_phy ultra_rx ultra_sim ultra_tx)
ultra_apply_standards(ofdm_fer)
add_test(NAME ofdm_fer_recording_self_test COMMAND ofdm_fer --self-test)
# Smoke: QPSK R1/2 at 12 dB Es/N0 on ITU Good decodes every one of 8 frames over two jobs.
add_test(NAME ofdm_fer_smoke COMMAND ofdm_fer --rung 5 --snr-db 12 --fading good --frames 8
                                     --jobs 2 --require-fer 0.01)
# The true estimate (genie.hpp): 64QAM R3/4 at 24 dB on ITU Poor decodes every frame handed the
# channel itself. Taps read off the frame's windows, or a chain at another phase, decode none.
add_test(NAME ofdm_fer_true_estimate COMMAND ofdm_fer --rung 13 --snr-db 24 --fading poor
                                     --estimate truth --frames 8 --jobs 2 --require-fer 0.01)
# A command line's exit code and output together: a refusal is the command line's (exit 2 with
# the usage line), never a failure inside a run; an accepted boundary runs (exit 0) and its row
# gives the input back exactly.
function(ofdm_fer_expect name exit pattern)
  string(JOIN "|" args ${ARGN})
  add_test(NAME ofdm_fer_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:ofdm_fer> "-DARGS=${args}"
                   -DEXIT=${exit} "-DPATTERN=${pattern}"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
  set_tests_properties(ofdm_fer_${name} PROPERTIES TIMEOUT 90)
endfunction()
# --noise residual reads every frame with the residuals behind a 2.4 kHz filter, and its reading
# rises above the LTS pair's (the skirts' distortion): the row's last column says so.
ofdm_fer_expect(reads_the_residuals 0 "read 4/4, partial 0, [+][0-9.]+ dB \\|" --rung 5 --snr-db 20
                --fading good --frames 4 --noise residual --if-filter 300,2700)
ofdm_fer_expect(prints_no_residuals_for_another_noise 0 "\\| 1 \\| - \\|" --rung 5 --snr-db 30
                --frames 1 --noise read)
# The independent CSV, timing and decode checks each get their own file and deadline.
# Together the instrumented runs can exhaust one CTest timeout on a busy TSan builder.
function(ofdm_fer_outcome_check name fixture)
  add_test(NAME ofdm_fer_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:ofdm_fer>
                   -DFILE=${CMAKE_CURRENT_BINARY_DIR}/ofdm_fer_${fixture}.csv
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_${fixture}.cmake)
  set_tests_properties(ofdm_fer_${name} PROPERTIES TIMEOUT 120)
endfunction()
ofdm_fer_outcome_check(appends_its_outcomes outcomes)
ofdm_fer_outcome_check(records_timing timing)
ofdm_fer_outcome_check(records_tx_interval recording)
ofdm_fer_outcome_check(decodes_at_the_selected_window windows)
# The paired analysis of those outcomes (tools/ofdm_fer/paired_outcomes.py) on crafted files.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME ofdm_fer_pairs_its_outcomes
         COMMAND ${CMAKE_COMMAND} -DPYTHON=${Python3_EXECUTABLE}
                 -DSCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/paired_outcomes.py
                 -DDIR=${CMAKE_CURRENT_BINARY_DIR}/paired_outcomes
                 -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_paired.cmake)
set_tests_properties(ofdm_fer_pairs_its_outcomes PROPERTIES TIMEOUT 120)
# Its statistics on constructed values (sweep_statistics.checks: SplitMix64's published outputs,
# the pinned draws, the ranks, the adverse end, crossing_cases.csv, the one-sided bound's
# convention) and the clip rule's verdict.
add_test(NAME paired_outcomes_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/paired_outcomes.py
                 --self-test)
add_test(NAME short_call_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_call.py)
add_test(NAME short_manifest_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_manifest.py)
add_test(NAME short_pair_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_pair.py)
add_test(NAME short_foreign_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_foreign.py)
add_test(NAME short_plan_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_plan.py)
add_test(NAME short_run_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_run.py)
add_test(NAME chirp_rows_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_chirp_rows.py)
# The reader on outcomes transfer_sweep itself writes: its header and rows, as the runner reads them.
add_test(NAME short_call_reads_transfer_sweep
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_call_written.py
                 $<TARGET_FILE:transfer_sweep>)
set(usage "usage: ofdm_fer")
ofdm_fer_expect(refuses_a_robust_rung 2 ${usage} --rung 1 --snr-db 12)
ofdm_fer_expect(renders_as_the_station 0 "channel SNR dB.*\\| station \\|" --rung 4,13 --snr-db 20
                --frames 2 --tx-clip station)
# The distortion is taken through the true path, whichever estimate is handed over.
ofdm_fer_expect(refuses_a_clock_with_the_true_channel 2 ${usage} --rung 4 --snr-db 0
                --estimate truth --clock-ppm 10)
ofdm_fer_expect(refuses_a_clock_with_the_full_noise 2 ${usage} --rung 4 --snr-db 0
                --noise full --clock-ppm 10)
# A short frame leaves carriers without data, whose gain nothing tells.
ofdm_fer_expect(refuses_the_true_channel_without_data_everywhere 2 ${usage} --rung 13 --snr-db 40
                --frame-cells 8 --estimate truth)
ofdm_fer_expect(refuses_the_full_noise_without_data_everywhere 2 ${usage} --rung 13 --snr-db 40
                --frame-cells 8 --estimate read --noise full)
# An extrinsic scale or a reliability file belongs to --estimate resoft alone, a scale of 1 too.
ofdm_fer_expect(refuses_a_unit_scale_without_resoft 2 ${usage} --rung 4 --snr-db 0
                --extrinsic-scale 1)
ofdm_fer_expect(refuses_reliability_without_resoft 2 ${usage} --rung 4 --snr-db 0
                --reliability rel.csv)
# resoft at the selected unit scale keeps the unsuffixed key; another scale names itself.
ofdm_fer_expect(resoft_unit_scale_keeps_its_key 0 "estimate resoft \\|" --rung 4 --snr-db 0
                --frames 2 --estimate resoft --extrinsic-scale 1)
ofdm_fer_expect(resoft_names_another_scale 0 "estimate resoft, extrinsic x0.5 \\|" --rung 4
                --snr-db 0 --frames 2 --estimate resoft --extrinsic-scale 0.5)
# A pilot spacing of 1 is refused (every cell a pilot); 0 (the geometry's own), 2 and 32 run.
ofdm_fer_expect(refuses_pilot_spacing_1 2 ${usage} --rung 5 --snr-db 30 --frames 1
                --pilot-spacing 1)
ofdm_fer_expect(refuses_an_unknown_noise 2 ${usage} --rung 5 --snr-db 12 --noise measured)
ofdm_fer_expect(refuses_an_unknown_estimate 2 ${usage} --rung 5 --snr-db 12 --estimate flat)
ofdm_fer_expect(refuses_an_unknown_prior 2 ${usage} --rung 5 --snr-db 12 --prior truth)
ofdm_fer_expect(refuses_fractional_frames 2 ${usage} --rung 5 --snr-db 12 --frames 1.5)
ofdm_fer_expect(refuses_repeated_jobs 2 ${usage} --rung 5 --snr-db 12 --jobs 1 --jobs 2)
ofdm_fer_expect(reads_the_estimator_options 0
                "estimate oracle, 8 observations \\| good \\| none \\| flat \\| design \\| 2 \\|"
                --rung 5 --snr-db 20 --frames 1 --estimate oracle --observations 8 --noise flat
                --prior design --pilot-spacing 2)
ofdm_fer_expect(refuses_short_cp 2 ${usage} --rung 5 --snr-db 30 --cp 95)
ofdm_fer_expect(refuses_cp_longer_than_fft 2 ${usage} --rung 5 --snr-db 30 --cp 1025)
ofdm_fer_expect(refuses_fractional_cp 2 ${usage} --rung 5 --snr-db 30 --cp 120.5)
ofdm_fer_expect(refuses_cp_on_narrow 2 ${usage} --rung 5 --snr-db 30 --cp 128 --geometry narrow)
ofdm_fer_expect(refuses_advance_past_cp 2 ${usage} --rung 5 --snr-db 30 --cp 120 --advance 121)
ofdm_fer_expect(refuses_clock_out_of_range 2 ${usage} --rung 5 --snr-db 30 --clock-ppm -201)
ofdm_fer_expect(runs_extended_cp_with_tx 0 "wide, CP 120, clock -50 ppm, advance 12"
                --rung 5 --snr-db 30 --cp 120 --advance 12 --clock-ppm -50 --noise residual
                --tx-clip 2.1 --frames 1)
# --frame-cells: a whole number of bytes at every modulation (8 cells) up to phy's 2592; the row
# names a shorter frame, and its frame decodes.
ofdm_fer_expect(refuses_frame_cells_not_a_multiple_of_8 2 ${usage} --rung 5 --snr-db 30
                --frame-cells 650)
ofdm_fer_expect(refuses_frame_cells_past_production 2 ${usage} --rung 5 --snr-db 30
                --frame-cells 2600)
ofdm_fer_expect(refuses_frame_cells_under_8 2 ${usage} --rung 5 --snr-db 30 --frame-cells 0)
# A frame too short for the rung's code (fec::isValid: the information and its 12 tail bits) is
# refused before any row: 8 cells leave rung 4 no information, 16 leave rung 7 8 bits for the
# tail; a list naming a valid rung first is refused whole. 8 cells carry rung 13, 24 rung 7.
ofdm_fer_expect(refuses_frame_cells_with_no_information 2 ${usage} --rung 4 --snr-db 30
                --frame-cells 8)
ofdm_fer_expect(refuses_frame_cells_short_of_the_tail 2 ${usage} --rung 7 --snr-db 30
                --frame-cells 16)
ofdm_fer_expect(refuses_a_list_with_one_frame_too_short 2 "^${usage}" --rung 13,7 --snr-db 30
                --frames 1 --frame-cells 16)
ofdm_fer_expect(runs_8_cells_of_rung_13 0 "wide, 8 cells \\|[^\n]*\\| 1/1 \\|" --rung 13
                --snr-db 40 --frames 1 --frame-cells 8)
ofdm_fer_expect(runs_24_cells_of_rung_7 0 "wide, 24 cells \\|[^\n]*\\| 1/1 \\|" --rung 7
                --snr-db 40 --frames 1 --frame-cells 24)
# 2592 given is the production frame and named as the default names it.
ofdm_fer_expect(names_2592_cells_as_production 0 "\\| 13 64QAM R3/4 \\| wide \\|" --rung 13
                --snr-db 40 --frames 1 --frame-cells 2592)
ofdm_fer_expect(runs_a_shorter_frame 0 "\\| 500 Hz, 648 cells \\|[^\n]*\\| 1/1 \\|" --rung 13
                --snr-db 40 --frames 1 --geometry narrow --frame-cells 648)
# The IF filter (sweep::parseIfFilter): -6 dB edges, a 100 Hz transition unless a skirt is given,
# its skirts inside 0 Hz .. Nyquist; a skirt and a tilt are given back, a fifth field refused.
ofdm_fer_expect(refuses_a_reversed_filter 2 ${usage} --rung 5 --snr-db 12 --if-filter 2700,300)
ofdm_fer_expect(refuses_a_filter_to_0_hz 2 ${usage} --rung 5 --snr-db 12 --if-filter 0,2700)
ofdm_fer_expect(refuses_a_skirt_reaching_0_hz 2 ${usage} --rung 5 --snr-db 12
                --if-filter 50,2700)
ofdm_fer_expect(accepts_a_skirt_above_0_hz 0 "\\| 50[.]5-2700 Hz \\|" --rung 5 --snr-db 30
                --frames 1 --if-filter 50.5,2700)
ofdm_fer_expect(refuses_a_filter_narrower_than_its_skirts 2 ${usage} --rung 5 --snr-db 12
                --if-filter 1250,1300)
ofdm_fer_expect(refuses_a_filter_past_nyquist 2 ${usage} --rung 5 --snr-db 12
                --if-filter 300,23950)
ofdm_fer_expect(accepts_a_filter_below_nyquist 0 "\\| 300-23949[.]5 Hz \\|" --rung 5 --snr-db 30
                --frames 1 --if-filter 300,23949.5)
ofdm_fer_expect(gives_fractional_edges_back 0 "\\| 300[.]25-2700[.]125 Hz \\|" --rung 5
                --snr-db 30 --frames 1 --if-filter 300.25,2700.125)
ofdm_fer_expect(gives_a_skirt_and_a_tilt_back 0 "\\| 300-2700 Hz skirt 150 Hz tilt -6 dB \\|"
                --rung 5 --snr-db 30 --frames 1 --if-filter 300,2700,150,-6)
ofdm_fer_expect(refuses_a_fifth_filter_field 2 ${usage} --rung 5 --snr-db 12
                --if-filter 300,2700,150,-6,1)
ofdm_fer_expect(refuses_a_tilt_past_12_db 2 ${usage} --rung 5 --snr-db 12
                --if-filter 300,2700,150,12.5)
# The SNR within [-60, 120] dB, the dial within the chirp's +-100 Hz, both given back exactly;
# a frame at either end of the dial decodes.
ofdm_fer_expect(refuses_an_snr_past_its_range 2 ${usage} --rung 5 --snr-db 500)
ofdm_fer_expect(refuses_an_snr_just_above_120 2 ${usage} --rung 5 --snr-db 120.000001)
ofdm_fer_expect(refuses_an_snr_just_below_minus_60 2 ${usage} --rung 5 --snr-db -60.000001)
ofdm_fer_expect(accepts_an_snr_of_120 0 "\\| 120 \\| 1/1 \\|" --rung 5 --snr-db 120 --frames 1)
ofdm_fer_expect(accepts_an_snr_of_minus_60 0 "\\| -60 \\| 0/1 \\|" --rung 5 --snr-db -60
                --frames 1)
# --tx-clip: both arms, each its own row, at equal PEP; the clip's arm delivers more Es/N0.
ofdm_fer_expect(runs_the_plain_tx_arm 0 "\\| 1/1 \\|[^\n]*\\| plain \\| -?[0-9.]+ \\| -?[0-9.]+ \\|" --rung 5 --snr-db 30
                --frames 1 --fading awgn --tx-clip 1.3)
ofdm_fer_expect(runs_the_clipped_tx_arm 0 "\\| 1/1 \\|[^\n]*\\| clip1[.]3 \\| -?[0-9.]+ \\| -?[0-9.]+ \\|" --rung 5
                --snr-db 30 --frames 1 --fading awgn --tx-clip 1.3)
ofdm_fer_expect(refuses_a_clip_of_0 2 ${usage} --rung 5 --snr-db 12 --tx-clip 0)
# A clip whose float level would be zero, or under half the RMS, is refused in both tools.
ofdm_fer_expect(refuses_a_clip_of_1e-60 2 ${usage} --rung 5 --snr-db 12 --tx-clip 1e-60)
ofdm_fer_expect(refuses_a_clip_under_half 2 ${usage} --rung 5 --snr-db 12 --tx-clip 0.49)
ofdm_fer_expect(refuses_a_clip_past_10 2 ${usage} --rung 5 --snr-db 12 --tx-clip 10.5)
ofdm_fer_expect(refuses_a_dial_past_100_hz 2 ${usage} --rung 5 --snr-db 12 --dial-hz 100.001)
ofdm_fer_expect(refuses_a_dial_of_1e308 2 ${usage} --rung 5 --snr-db 12 --dial-hz 1e308)
ofdm_fer_expect(decodes_at_a_dial_of_minus_100_hz 0 "\\| 1/1 \\|.*\\| -100 \\| 1 \\|" --rung 5
                --snr-db 30 --frames 1 --dial-hz -100)
ofdm_fer_expect(decodes_at_a_dial_of_100_hz 0 "\\| 1/1 \\|.*\\| 100 \\| 1 \\|" --rung 5 --snr-db 30
                --frames 1 --dial-hz 100)
ofdm_fer_expect(gives_a_fractional_dial_back 0 "\\| 7[.]3 \\| 1 \\|" --rung 5 --snr-db 30
                --frames 1 --dial-hz 7.3)
# The advance and lock error reach the CP of the geometry given, no further.
ofdm_fer_expect(refuses_an_advance_past_the_cp 2 ${usage} --rung 5 --snr-db 30 --advance 128.5)
ofdm_fer_expect(refuses_a_negative_advance 2 ${usage} --rung 5 --snr-db 30 --advance -1)
ofdm_fer_expect(refuses_a_lock_error_past_the_cp 2 ${usage} --rung 5 --snr-db 30
                --lock-error -128.5)
ofdm_fer_expect(labels_the_advance_and_lock 0 "\\| 500 Hz, advance 192, lock -192 \\| awgn \\|.*\\| 1/1 \\|"
                --rung 5 --snr-db 30 --frames 1 --fading awgn --geometry narrow --advance 192
                --lock-error -192)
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
                       PASS_REGULAR_EXPRESSION "\\| chosen \\| ${d} \\|")
endforeach()

# The tone ACK through the modem's own receiver: FER over the window, and noise's false acceptances.
add_executable(ack_probe ack_probe/main.cpp ack_probe/options.cpp ack_probe/self_test.cpp
                         ack_probe/study.cpp ack_probe/trial.cpp)
target_include_directories(ack_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ack_probe PRIVATE sweep_common ultra_rx ultra_sim ultra_tx ultra_wire)
ultra_apply_standards(ack_probe)
# Smoke: four ACKs at 0 dB on Good all decode, over two jobs, and two at the window's first start;
# the noise mode runs, alone and with another call's ACK; and a misspelled option, noise given an
# SNR and an ACK placed past the window are refused (exit 2).
add_test(NAME ack_probe_fer COMMAND ack_probe fer --snr-db 0 --fading good --trials 4 --jobs 2
                                    --require-all 1)
add_test(NAME ack_probe_fer_placed COMMAND ack_probe fer --snr-db 0 --fading good --trials 2
                                           --place-s 0 --require-all 1)
add_test(NAME ack_probe_noise COMMAND ack_probe noise --trials 4 --jobs 2)
add_test(NAME ack_probe_noise_mismatched COMMAND ack_probe noise --trials 2 --mismatched-ack-db 10)
add_test(NAME ack_probe_self_test COMMAND ack_probe self-test)
add_test(NAME ack_probe_rejects_unknown COMMAND ack_probe fer --snr-db 0 --trails 4)
add_test(NAME ack_probe_rejects_noise_snr COMMAND ack_probe noise --snr-db 0)
add_test(NAME ack_probe_rejects_place_past_window COMMAND ack_probe fer --snr-db 0 --place-s 1.6)
set_tests_properties(ack_probe_rejects_unknown ack_probe_rejects_noise_snr
                     ack_probe_rejects_place_past_window PROPERTIES WILL_FAIL TRUE)

# The M2 gate: two whole stations CONNECT over the simulated air (docs/design/tools.md).
# The sweeps' stations and command line: connect_sweep and transfer_sweep run the same stations.
add_library(sweep_common STATIC sweep_common/end_name.cpp sweep_common/if_filter.cpp sweep_common/options.cpp
                                sweep_common/outcomes.cpp sweep_common/stations.cpp
                                sweep_common/statistics.cpp)
target_include_directories(sweep_common PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sweep_common PUBLIC ultra_engine ultra_sim)
ultra_apply_standards(sweep_common)
# sweep::crossingDb and paired_outcomes.py's mirror (sweep_statistics.py) on one set of curves.
add_executable(sweep_crossing_cases sweep_common/crossing_cases.cpp)
target_link_libraries(sweep_crossing_cases PRIVATE sweep_common)
ultra_apply_standards(sweep_crossing_cases)
add_test(NAME sweep_crossing_cases
         COMMAND sweep_crossing_cases ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/crossing_cases.csv)

add_executable(connect_sweep connect_sweep/main.cpp connect_sweep/row.cpp connect_sweep/truth.cpp
                             connect_sweep/row_self_test.cpp connect_sweep/run.cpp)
target_include_directories(connect_sweep PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(connect_sweep PRIVATE sweep_common)
ultra_apply_standards(connect_sweep)
# Its corners in CI, one seed each: the gate's AWGN floor, and Good with a dial offset, a clock
# offset and VOX radios. A run that does not connect at both ends fails.
add_test(NAME connect_sweep_awgn COMMAND connect_sweep --snr-db -12 --seeds 1 --require 1)
add_test(NAME connect_sweep_good_vox
         COMMAND connect_sweep --snr-db -8 --fading good --dial-hz 7.3 --clock-ppm 100 --vox 1
                 --seeds 1 --require 1)
# The row logic and the parsing; three command lines that must exit 2 (an SNR list of one empty
# item with a requirement, a misspelled option, --require-judged 2); the AWGN cell with its timeout
# before two spread control frames can finish, which must exit 3; and the Good cell under the sign-off's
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
connect_sweep_exits(connect_sweep_timeout_counts 3 --snr-db -12 --seeds 1 --timeout-s 14.5 --require 1)
connect_sweep_exits(connect_sweep_good_unjudged 3 --snr-db -8 --fading good --seeds 1 --require 1
                    --require-judged 1)

# The same chirpless W2 recording at each reply-window end.
add_executable(s7_placement s7_placement/main.cpp s7_placement/record.cpp s7_placement/receive.cpp
               s7_placement/score.cpp s7_placement/self_test.cpp sync_cost/cpu.cpp
               sweep_common/options.cpp)
target_include_directories(s7_placement PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(s7_placement PRIVATE ultra_rx ultra_sim ultra_tx)
ultra_apply_standards(s7_placement)
add_test(NAME s7_placement_self_test COMMAND s7_placement --self-test)
add_test(NAME s7_placement_csv
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/s7_placement/test_outcomes.py
                 $<TARGET_FILE:s7_placement>)
# The short comparison in CI. The complete transmitter grid is run before a placement study.
add_executable(test_s7_placement_render ../tests/test_main.cpp
                                       ../tests/tools/test_s7_placement_render.cpp
                                       s7_placement/record.cpp)
target_include_directories(test_s7_placement_render PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
                                                           ${CMAKE_SOURCE_DIR}/tests)
target_link_libraries(test_s7_placement_render PRIVATE ultra_rx ultra_sim ultra_tx)
ultra_apply_standards(test_s7_placement_render)
add_test(NAME s7_placement_render COMMAND test_s7_placement_render --only placementMatchesTheStream)

# The cost of finding an OFDM frame, measured against the same samples with known timing.
# A dual chirp of any geometry through a simulated path (sync.md, Short chirps).
add_executable(chirp_probe chirp_probe/main.cpp)
target_link_libraries(chirp_probe PRIVATE sweep_common ultra_sync ultra_sim)
ultra_apply_standards(chirp_probe)
add_test(NAME chirp_probe_self_test COMMAND chirp_probe --self-test)
add_executable(sync_cost sync_cost/main.cpp sync_cost/report.cpp sync_cost/self_test.cpp
                         sync_cost/trial.cpp sync_cost/statistics.cpp sync_cost/cpu.cpp
                         sync_cost/noise.cpp sweep_common/options.cpp)
target_include_directories(sync_cost PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sync_cost PRIVATE ultra_rx ultra_sim ultra_tx ultra_link)
ultra_apply_standards(sync_cost)
add_test(NAME sync_cost_self_test COMMAND sync_cost --self-test)
function(sync_cost_expect name code pattern)
  string(JOIN "|" args ${ARGN})
  add_test(NAME sync_cost_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:sync_cost> "-DARGS=${args}"
                   -DEXIT=${code} "-DPATTERN=${pattern}"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endfunction()
sync_cost_expect(clean 0 "acquired [|] 1/1 .*handed [|] 1/1"
                 --rung 5 --snr-db 40 --tx-clip off --fading awgn --frames 1
                 --order up-down --clock-ppm 200)
sync_cost_expect(duplicate_level 2 "usage: sync_cost" --rung 5 --snr-db 1,1.0
                 --tx-clip 1.6,4 --frames 1)
sync_cost_expect(seed_overflow 2 "usage: sync_cost" --rung 5 --snr-db 1 --tx-clip off
                 --seed 18446744073709551615 --frames 2)
sync_cost_expect(fractional_passes 2 "usage: sync_cost" --rung 13 --snr-db 1 --tx-clip 2.1,1.5)
sync_cost_expect(noise_duration 2 "usage: sync_cost" --rung 5 --snr-db 40 --tx-clip off
                 --noise-seconds 108001)
sync_cost_expect(noise_exposure 0 "Noise only, a 1.200 s chirp: 1 s, pairs 0 .*Zero pairs, Poisson one-sided 95% upper 10784.63618/h"
                 --rung 5 --snr-db 40 --tx-clip off --fading awgn --frames 1 --noise-seconds 1)
# S7's chirpless arm: the frame after a reply window of noise, found by its LTS pair.
sync_cost_expect(structure_clean 0 "acquired [|] 1/1 .*handed [|] 1/1"
                 --rung 5 --snr-db 40 --tx-clip station --fading awgn --frames 1
                 --acquire structure --prior-error-hz 2)
sync_cost_expect(chirp_prior_error 2 "usage: sync_cost" --rung 5 --snr-db 40 --tx-clip off
                 --prior-error-hz 2)
sync_cost_expect(output_error 1 "sync_cost:" --rung 5 --snr-db 1 --tx-clip off
                 --frames 1 --outcomes ${CMAKE_CURRENT_BINARY_DIR})

add_test(NAME sync_cost_csv
         COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/sync_cost/test_outcomes.py
                 $<TARGET_FILE:sync_cost>)

# lts_null: S7's false-candidate study, reply windows of one scene searched as rx searches them.
add_executable(lts_null lts_null/main.cpp lts_null/window.cpp sweep_common/options.cpp)
target_include_directories(lts_null PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(lts_null PRIVATE ultra_rx ultra_sim ultra_link)
ultra_apply_standards(lts_null)
add_executable(test_lts_null ../tests/test_main.cpp ../tests/tools/test_lts_null.cpp
                             lts_null/window.cpp)
target_include_directories(test_lts_null PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/tests)
target_link_libraries(test_lts_null PRIVATE ultra_rx ultra_sim ultra_tx ultra_link)
ultra_apply_standards(test_lts_null)
add_test(NAME lts_null_counts COMMAND test_lts_null)
function(lts_null_expect name code pattern)
  string(JOIN "|" args ${ARGN})
  add_test(NAME lts_null_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:lts_null> "-DARGS=${args}"
                   -DEXIT=${code} "-DPATTERN=${pattern}"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endfunction()
lts_null_expect(no_seed 2 "usage: lts_null" --windows 1)
lts_null_expect(no_windows 2 "usage: lts_null" --seed 1 --windows 0)
lts_null_expect(unknown_scene 2 "usage: lts_null" --seed 1 --scene tone)
lts_null_expect(output_error 1 "lts_null: cannot open" --seed 1 --windows 1
                --outcomes ${CMAKE_CURRENT_BINARY_DIR})
add_test(NAME lts_null_report
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/lts_null/test_summarize.py
                 $<TARGET_FILE:lts_null>)

# station_live: one station on a real sound card. CI has no card: it checks the command line.
if(TARGET ultra_app)
  add_executable(station_live station_live/main.cpp station_live/live.cpp station_live/plan.cpp
                              station_live/self_test.cpp)
  target_include_directories(station_live PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(station_live PRIVATE sweep_common ultra_app ultra_audio ultra_engine
                        ultra_rig)
  ultra_apply_standards(station_live)
  ultra_operator_program(station_live)
  add_test(NAME station_live_self_test COMMAND station_live --self-test)
  # What packaging/try_package asks of it on a clean machine.
  add_test(NAME station_live_radios COMMAND station_live --radios)
  set_tests_properties(station_live_radios PROPERTIES PASS_REGULAR_EXPRESSION "1036  Yaesu FT-891")
  add_test(NAME station_live_version COMMAND station_live --version)
  set_tests_properties(station_live_version PROPERTIES PASS_REGULAR_EXPRESSION "station_live [0-9a-z]")
  # A signal under way, with a card and a transmit switch of the test's own.
  add_executable(test_station_live ../tests/test_main.cpp ../tests/tools/test_station_live.cpp
                                   station_live/live.cpp)
  target_include_directories(test_station_live PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ../tests
                                                       ../tests/app)
  target_link_libraries(test_station_live PRIVATE sweep_common ultra_app ultra_audio ultra_engine
                        ultra_rig ultra_sim)
  ultra_apply_standards(test_station_live)
  ultra_ship_hamlib(test_station_live)
  add_test(NAME station_live_stop COMMAND test_station_live)
  set_tests_properties(station_live_stop PROPERTIES TIMEOUT 300)
endif()

# cable_station: one station on a virtual sound cable, for cable_calls.py. CI has no cable.
if(TARGET ultra_app)
  add_executable(cable_station cable_station/main.cpp cable_station/probed_machine.cpp
                               cable_station/teller.cpp)
  target_include_directories(cable_station PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(cable_station PRIVATE sweep_common ultra_app ultra_audio ultra_engine
                        ultra_sim)
  ultra_apply_standards(cable_station)
endif()
add_test(NAME cable_calls_verdict
         COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/cable_calls/test_verdict.py)

# ofdm_peak_probe: tx's OFDM peak control measured on phy's frames, before any channel.
add_executable(ofdm_peak_probe ofdm_peak_probe/main.cpp ofdm_peak_probe/measure.cpp)
target_include_directories(ofdm_peak_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ofdm_peak_probe PRIVATE ultra_tx ultra_sim)
ultra_apply_standards(ofdm_peak_probe)
add_test(NAME ofdm_peak_probe_smoke COMMAND ofdm_peak_probe --trials 2)
add_test(NAME ofdm_peak_probe_self_test COMMAND ofdm_peak_probe --self-test)
add_test(NAME ofdm_peak_probe_refuses_a_fractional_count COMMAND ofdm_peak_probe --trials 2.5)
set_tests_properties(ofdm_peak_probe_refuses_a_fractional_count PROPERTIES WILL_FAIL TRUE)
# One command line, its exit code and its output together (expect_exit.cmake).
# A 500 Hz key-down is 445,634 samples, its filter designed with the response bound. Measured
# on the Linux gate (6eba5857), each 500 Hz case takes about 10 s in Release, 100 s in Debug and
# under ASan, and 174-300 s under TSan at -j8: the limit is sized per build, about 3x its time.
if(ULTRA_TSAN)
  set(peak_probe_seconds 900)
elseif(ULTRA_SANITIZE OR CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(peak_probe_seconds 450)
else()
  set(peak_probe_seconds 300)
endif()
math(EXPR peak_probe_timeout "${peak_probe_seconds} + 30")
function(peak_probe_expect name code pattern)
  string(REPLACE ";" "|" args "${ARGN}")
  add_test(NAME ofdm_peak_probe_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:ofdm_peak_probe> "-DARGS=${args}"
                   -DEXIT=${code} "-DPATTERN=${pattern}" -DSECONDS=${peak_probe_seconds}
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
  set_tests_properties(ofdm_peak_probe_${name} PROPERTIES TIMEOUT ${peak_probe_timeout})
endfunction()
# A transition the designer refuses for a geometry asked for exits 2 before any row: wideband's
# flat edge is 117.1875 Hz, so a skirt that wide reaches 0 Hz.
foreach(t 117.1875 120 400)
  peak_probe_expect(refuses_a_${t}_hz_transition 2 "no band filter for wide" --trials 1
                    --transition-hz ${t})
endforeach()
peak_probe_expect(runs_500_hz_alone_at_120_hz 0 "[|] 500 Hz [|] 6 [|] QPSK" --trials 1
                  --transition-hz 120 --geometry narrow)
# phy's spacing by default (6 at 500 Hz: 2592 QPSK cells in 149 symbols, a 445,634-sample key-down);
# an override is labelled and shortens the frame (142 symbols at 8, 15,680 samples fewer).
peak_probe_expect(spaces_500_hz_pilots_as_phy 0 "[|] 500 Hz [|] 6 [|] QPSK [|] none [|][^\n]*445634 / "
                  --trials 1 --geometry narrow)
peak_probe_expect(labels_an_overridden_spacing 0 "spacing overridden[^\n]*\n[^|]*[|][^\n]*\n[^\n]*\n[|] 500 Hz [|] 8 [|] QPSK [|] none [|][^\n]*429954 / "
                  --trials 1 --geometry narrow --pilot-spacing 8)
peak_probe_expect(refuses_another_geometry 2 "usage" --trials 1 --geometry poor)
peak_probe_expect(refuses_a_clip_of_1e-60 2 "usage" --trials 1 --clip 1e-60)
peak_probe_expect(refuses_a_clip_under_half 2 "usage" --trials 1 --clip 0.49)

# The M3 gate: a file between two whole stations over the simulated air (docs/design/tools.md).
# Everything but main is a library, so its tests link the tool's own code.
find_package(Threads REQUIRED)
add_library(transfer_sweep_calls STATIC transfer_sweep/accounting.cpp transfer_sweep/calls.cpp
                                        transfer_sweep/ack_claims.cpp transfer_sweep/air_timeline.cpp
                                        transfer_sweep/caller_proof.cpp
                                        transfer_sweep/air_cost.cpp transfer_sweep/member_outcomes.cpp
                                        transfer_sweep/audit.cpp transfer_sweep/sent_data.cpp
                                        transfer_sweep/sent_path.cpp transfer_sweep/write_timeline.cpp
                                        transfer_sweep/write_readings.cpp
                                        transfer_sweep/cells.cpp transfer_sweep/run.cpp
                                        transfer_sweep/scene.cpp transfer_sweep/study.cpp
                                        transfer_sweep/trace.cpp)
target_include_directories(transfer_sweep_calls PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(transfer_sweep_calls PUBLIC sweep_common ultra_link ultra_phy
                                                  Threads::Threads)
ultra_apply_standards(transfer_sweep_calls)
add_executable(transfer_sweep transfer_sweep/main.cpp)
target_link_libraries(transfer_sweep PRIVATE transfer_sweep_calls)
ultra_apply_standards(transfer_sweep)
# Smoke in CI: 150 bytes at 10 dB AWGN, one seed, delivered; a malformed line is refused.
add_test(NAME transfer_sweep_clean COMMAND transfer_sweep --snr-db 10 --file-bytes 150 --seeds 1
                                           --timeout-s 400 --require 1)
add_test(NAME transfer_sweep_rejects_unknown COMMAND transfer_sweep --snr-db 10 --file-kb 1)
set_tests_properties(transfer_sweep_rejects_unknown PROPERTIES WILL_FAIL TRUE)
# Each whole-call option refused with exit 2 and its reason. A line wrongly accepted ends within
# its 0.02 s deadline per call, not ctest's.
function(transfer_sweep_refuses name pattern)
  string(JOIN "|" args --arm hold --rung 4 --timeout-s 0.02
              --out ${CMAKE_CURRENT_BINARY_DIR}/refused_${name} ${ARGN})
  add_test(NAME transfer_sweep_refuses_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:transfer_sweep> "-DARGS=${args}" -DEXIT=2
                   "-DPATTERN=${pattern}" -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endfunction()
transfer_sweep_refuses(snr_ba_not_a_number "--snr-ba-db S" --snr-db 3 --snr-ba-db x)
transfer_sweep_refuses(snr_ba_outside_the_matrix "within SPEC's matrix" --snr-db 3 --snr-ba-db 26)
transfer_sweep_refuses(a_repeated_snr_ba "two cells alike" --snr-db 3 --snr-ba-db 1,1)
transfer_sweep_refuses(an_unknown_direction "--direction ab[|]ba" --snr-db 3 --direction ac)
transfer_sweep_refuses(a_repeated_direction "two cells alike" --snr-db 3 --direction ba,ba)
transfer_sweep_refuses(a_level_without_its_db "--level T:DB" --snr-db 3 --level 0)
transfer_sweep_refuses(a_level_back_in_time "--level T:DB" --snr-db 3 --level 1:0,0.5:-3)
transfer_sweep_refuses(a_level_ba_ending_in_a_comma "--level-ba T:DB" --snr-db 3
                       --level-ba 0:0,)
transfer_sweep_refuses(an_unknown_band "--geometry wide[|]narrow" --snr-db 3 --geometry mid)
transfer_sweep_refuses(a_filter_upside_down "--if-filter LOW" --snr-db 3 --if-filter 1750,1250)
transfer_sweep_refuses(a_bad_fade "--slow-fade SIGMA_DB" --snr-db 3 --slow-fade 3:0)
transfer_sweep_refuses(a_fade_and_a_script "--slow-fade replaces" --snr-db 3
                       --slow-fade 3:60 --level-ba 1:2)
transfer_sweep_refuses(a_repeated_burst "--wish BURST" --snr-db 3 --wish 1:4,1:5)
transfer_sweep_refuses(a_robust_wish "--wish BURST" --snr-db 3 --wish 1:3)
transfer_sweep_refuses(readings_neither_on_nor_off "--readings 0[|]1" --snr-db 3 --readings 2)
transfer_sweep_refuses(a_forced_chirp "a short call's frames" --snr-db 3 --frame3-chirp short)
# A forced frame chirp is a paired measurement's arm: full or short, on a two-station call.
function(transfer_sweep_refuses_forced name pattern)
  string(JOIN "|" args --snr-db 3 --seeds 1 --timeout-s 0.02 ${ARGN})
  add_test(NAME transfer_sweep_refuses_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:transfer_sweep> "-DARGS=${args}" -DEXIT=2
                   "-DPATTERN=${pattern}" -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endfunction()
transfer_sweep_refuses_forced(a_chirp_neither_full_nor_short "full[|]short" --frame3-chirp long)
transfer_sweep_refuses_forced(a_forced_chirp_in_contention "a short call's frames"
                              --frame4-chirp short --contention crossed)
# Without --arm each is refused: the markdown rows are A to B at one SNR, with no script.
foreach(option IN ITEMS snr-ba-db:3 direction:ba level:0:0 level-ba:0:0 slow-fade:3:60 wish:1:4
               readings:1
               geometry:narrow if-filter:1250,1750)
  string(REPLACE ":" ";" fields ${option})
  list(POP_FRONT fields key)
  string(JOIN ":" value ${fields})
  string(REPLACE "-" "_" name ${key})
  add_test(NAME transfer_sweep_refuses_${name}_without_arm
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:transfer_sweep>
                   "-DARGS=--snr-db|3|--seeds|1|--timeout-s|0.02|--${key}|${value}" -DEXIT=2
                   "-DPATTERN=need --arm"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endforeach()

# Accounting and the cells' paths run on every build. The isolated calls run two whole
# stations and take 546 s on an unoptimised Windows build, too close to the hang bound.
add_executable(test_transfer_sweep ../tests/test_main.cpp ../tests/tools/test_accounting.cpp
                                   ../tests/tools/test_jobs.cpp ../tests/tools/test_call_records.cpp
                                   ../tests/tools/test_ack_claims.cpp
               ../tests/tools/test_ack_claims_restart.cpp ../tests/tools/test_air_timeline.cpp
                                   ../tests/tools/test_caller_proof.cpp
                                   ../tests/tools/test_air_cost.cpp ../tests/tools/test_member_outcomes.cpp
                                   ../tests/tools/test_audit.cpp ../tests/tools/test_sent_data.cpp
                                   ../tests/tools/test_sent_chirp.cpp
                                   ../tests/tools/test_sent_path.cpp ../tests/tools/test_write_timeline.cpp
                                   ../tests/tools/test_write_readings.cpp
                                   ../tests/tools/test_study_call.cpp
                                   ../tests/tools/test_sweep_paths.cpp
                                   ../tests/tools/test_sweep_calls.cpp)
target_include_directories(test_transfer_sweep PRIVATE ${CMAKE_SOURCE_DIR}/tests)
target_link_libraries(test_transfer_sweep PRIVATE transfer_sweep_calls)
ultra_apply_standards(test_transfer_sweep)
add_test(NAME transfer_sweep_accounting COMMAND test_transfer_sweep --shard 0/1)
set_tests_properties(transfer_sweep_accounting PROPERTIES PROCESSORS 5 TIMEOUT 60)

set(sweep_isolated theFileGoesFromBToAWhenBSends aWholeCallTracksTheShortHandshakeAndItsFallback
                   onlyVerdictsThroughTheLastAirSampleCount
                   aShortCallAuditsTheWeatherBulletinAndItsRawControl
                   aScriptedClimbReachesTheReceiverWhenBSends theHoldArmsFirstAckCommandsNothing
                   aStoppedBurstKeepsItsSequenceNumbersAcrossARecut)
set(whole_calls_py "${CMAKE_SOURCE_DIR}/tests/tools/test_whole_calls.py")
if(ULTRA_SANITIZE OR ULTRA_TSAN OR ULTRA_SANITIZER_SIZED)
  target_compile_definitions(test_transfer_sweep PRIVATE ULTRA_SANITIZER_SIZED=1)
  # Three live cases together took 1,082 s under ASan. Give each the hang bound,
  # and check the complete isolated registry even for a filtered CTest run.
  add_test(NAME transfer_sweep_swapped_call_registry
           COMMAND test_transfer_sweep --check-isolated ${sweep_isolated})
  set_tests_properties(transfer_sweep_swapped_call_registry PROPERTIES
                       FIXTURES_SETUP sweep_registry TIMEOUT 60)
  foreach(name IN LISTS sweep_isolated)
    add_test(NAME transfer_sweep_swapped_call_${name} COMMAND test_transfer_sweep --only ${name})
    set_tests_properties(transfer_sweep_swapped_call_${name} PROPERTIES
                         FIXTURES_REQUIRED sweep_registry SKIP_RETURN_CODE 77 TIMEOUT 1200)
  endforeach()
else()
  add_test(NAME transfer_sweep_swapped_call COMMAND test_transfer_sweep --isolated ${sweep_isolated})
  set_tests_properties(transfer_sweep_swapped_call PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 600)
endif()
# SweepPlan's sweeps together pass 180 s in a debug or sanitizer build, and each method has a
# directory of its own: a job each, by unittest's own selection, so a new method gets one too.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${whole_calls_py}"
             "${CMAKE_SOURCE_DIR}/tests/tools/whole_call_fixtures.py")
execute_process(COMMAND "${Python3_EXECUTABLE}" -I -B "${whole_calls_py}" --list-plan
                OUTPUT_VARIABLE sweep_plan OUTPUT_STRIP_TRAILING_WHITESPACE
                COMMAND_ERROR_IS_FATAL ANY)
if(NOT sweep_plan)
  message(FATAL_ERROR "SweepPlan has no test methods")
endif()
# All comparisons inside WholeCalls share a single pair of real sweeps.
foreach(suite IN ITEMS ${sweep_plan} SweepPaths SweepAudit WholeCalls)
  add_test(NAME transfer_sweep_whole_calls_${suite}
           COMMAND ${Python3_EXECUTABLE} -I -B "${whole_calls_py}"
                   $<TARGET_FILE:transfer_sweep> ${suite})
  set_tests_properties(transfer_sweep_whole_calls_${suite} PROPERTIES PROCESSORS 2 TIMEOUT 180)
endforeach()
# Whole calls through a radio's dial moving (sim::DialProfile): a step and a drift, in their own
# executable so its isolated job is theirs alone.
add_executable(test_dial_swing ../tests/test_main.cpp ../tests/tools/test_dial_swing.cpp)
target_include_directories(test_dial_swing PRIVATE ${CMAKE_SOURCE_DIR}/tests)
target_link_libraries(test_dial_swing PRIVATE transfer_sweep_calls)
ultra_apply_standards(test_dial_swing)
add_test(NAME transfer_sweep_dial_swing
         COMMAND test_dial_swing --isolated aWidebandCallKeepsItsFileThroughAFourHertzStep
                 aRobustCallKeepsItsFileThroughAFourHertzStep aWidebandCallKeepsItsFileThroughADrift)
add_test(NAME transfer_sweep_paired_calls
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_SOURCE_DIR}/tests/tools/test_paired_calls.py)
foreach(study IN ITEMS s5a s5a_report air_picture fit_rung_curves)
  add_test(NAME transfer_sweep_${study}
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_SOURCE_DIR}/tests/tools/test_${study}.py)
endforeach()
# The Pi render timing's merge refuses an incomplete run (docs/study/pi_timing).
add_test(NAME pi_render_merge
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_SOURCE_DIR}/docs/study/pi_timing/render/test_merge.py)
# The Pi runner against stand-in tools: it is a bash script, so where bash runs it.
if(UNIX)
  add_test(NAME pi_render_runner
           COMMAND ${Python3_EXECUTABLE} -I -B
                   ${CMAKE_SOURCE_DIR}/docs/study/pi_timing/render/test_pi_render_run.py)
endif()

# Robust DATA and call frames against the channel SNR through the production path, on the sweeps'
# scale (docs/design/tools.md).
add_executable(robust_fer robust_fer/control.cpp robust_fer/control_sweep.cpp
                          robust_fer/control_test.cpp robust_fer/chirp_sweep.cpp
                          robust_fer/frame.cpp
                          robust_fer/foreign.cpp robust_fer/foreign_row.cpp
                          robust_fer/foreign_sweep.cpp robust_fer/foreign_test.cpp
                          robust_fer/main.cpp robust_fer/measure.cpp
                          robust_fer/plan.cpp robust_fer/self_test.cpp
                          robust_fer/short_pair.cpp robust_fer/short_pair_test.cpp
                          robust_fer/short_sweep.cpp robust_fer/traffic.cpp
                          robust_fer/traffic_test.cpp)
target_include_directories(robust_fer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(robust_fer PRIVATE sweep_common Threads::Threads)
ultra_apply_standards(robust_fer)
# The statistics and the judge on values built by hand, then frames end to end: DQPSK R1/4 at 0 dB
# AWGN decodes, its chirp reading the plan's SNR, the same twice for one seed; -40 dB decodes none.
add_test(NAME robust_fer_self_test COMMAND robust_fer --self-test)
add_test(NAME robust_fer_control_self_test COMMAND robust_fer --control self-test)
add_test(NAME robust_fer_foreign_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_common/test_short_foreign.py --station
                 $<TARGET_FILE:robust_fer>)
foreach(kind connect answer disconnect)
  string(JOIN "|" args --control ${kind} --modem spread --frames 1 --seed 72001 --snr-db 10)
  add_test(NAME robust_fer_control_${kind}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:robust_fer> "-DARGS=${args}" -DEXIT=0
                   "-DPATTERN=,${kind},spread,[^\n]*,72001,1,0,1,[^\n]*,spread"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endforeach()
# The short call's frames 3 and 4 behind each chirp: both decode on AWGN at 20 dB.
foreach(code 224 336)
  string(JOIN "|" args --control short-chirp --code ${code} --fading awgn --snr-db 20 --frames 2
                       --seed 1)
  add_test(NAME robust_fer_short_chirp_${code}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:robust_fer> "-DARGS=${args}" -DEXIT=0
                   "-DPATTERN=awgn,20,${code},1,1,[^\n]*,1,1\n"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endforeach()
# --outcomes: each point's lines count what its row prints, and two arms pair frame by frame.
add_test(NAME robust_fer_writes_its_outcomes
         COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/robust_fer/test_outcomes.py
                 $<TARGET_FILE:robust_fer> ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/paired_outcomes.py
                 ${CMAKE_CURRENT_BINARY_DIR}/robust_fer_outcomes)
# A hang bound: 48 DQPSK frames rendered and read took 103-120 s on the hosted Windows Debug runner
# (run 50141815648 timed out at 120 s), a few seconds in Release.
set_tests_properties(robust_fer_writes_its_outcomes PROPERTIES PROCESSORS 4 TIMEOUT 300)
# rate's decode curves from those outcomes (rate.md, The curves): a curve and an offset of known
# truth come back inside their whole-seed intervals; one curve predicts another through two offsets,
# a frame without a carrier SNR at odds 0; a shift pools a modem's curves, the modems robust_fer's.
add_test(NAME rate_curves_self_test
         COMMAND ${Python3_EXECUTABLE} -I -B
                 ${CMAKE_CURRENT_SOURCE_DIR}/robust_fer/test_rate_curves.py
                 $<TARGET_FILE:robust_fer> ${CMAKE_CURRENT_BINARY_DIR}/rate_curves)
# Smoke: DQPSK R1/4 at 10 dB on AWGN decodes all 4 frames over two jobs; rung 1 (spread) at -10 dB
# the same.
add_test(NAME robust_fer_smoke COMMAND robust_fer --rung 3 --snr-db 10 --frames 4 --jobs 2
                                       --require-fer 0.01)
add_test(NAME robust_fer_smoke_rung_1 COMMAND robust_fer --rung 1 --snr-db -10 --frames 4 --jobs 2
                                              --require-fer 0.01)
# A command line it must refuse (exit 2 with the usage line): an OFDM rung, a rung or an SNR given
# twice, a dial past the chirp's +-100 Hz, a clock the cards cannot run, no frames, 65 jobs, a
# misspelled option, a tx label without --outcomes or with a comma, a read budget of two fields or
# of a fraction, a reversed IF filter.
function(robust_fer_refuses name)
  string(JOIN "|" args ${ARGN})
  add_test(NAME robust_fer_refuses_${name}
           COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:robust_fer> "-DARGS=${args}" -DEXIT=2
                   "-DPATTERN=usage: robust_fer"
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/ofdm_fer/expect_exit.cmake)
endfunction()
robust_fer_refuses(an_ofdm_rung --rung 4 --snr-db -10)
robust_fer_refuses(a_rung_twice --rung 1,1 --snr-db -10)
robust_fer_refuses(an_snr_twice --rung 1 --snr-db -10,-10.0)
robust_fer_refuses(a_dial_past_100_hz --rung 1 --snr-db -10 --dial-hz 100.5)
robust_fer_refuses(a_clock_past_the_cards --rung 1 --snr-db -10 --clock-ppm 19900)
robust_fer_refuses(no_frames --rung 1 --snr-db -10 --frames 0)
robust_fer_refuses(65_jobs --rung 1 --snr-db -10 --jobs 65)
robust_fer_refuses(a_misspelled_option --rung 1 --snr-db -10 --frame 2)
robust_fer_refuses(a_tx_label_without_outcomes --rung 1 --snr-db -10 --tx-label a)
robust_fer_refuses(a_tx_label_with_a_comma --rung 1 --snr-db -10 --outcomes x.csv --tx-label a,b)
robust_fer_refuses(a_read_budget_of_two_fields --rung 1 --snr-db -10 --read-budget 18144:3541)
robust_fer_refuses(a_read_budget_of_a_fraction --rung 1 --snr-db -10 --read-budget 18144:3541.5:339)
robust_fer_refuses(a_reversed_filter --rung 1 --snr-db -10 --if-filter 2700,300)
robust_fer_refuses(mixed_modes --control connect --modem spread --frames 1 --seed 72001
                   --snr-db -13 --rung 1)
robust_fer_refuses(noise_with_signal --control listen --modem spread --frames 1 --seed 72501
                   --snr-db -13)
robust_fer_refuses(crossing_panels --control answer --modem spread --frames 2 --seed 72500
                   --snr-db -13)
robust_fer_refuses(retired_modem --control peer --modem fsk16 --frames 1 --seed 72501)
robust_fer_refuses(an_unknown_arm --control peer --modem unknown --frames 1 --seed 72501)

# render_bound: S4a's render time from a key-down's decision to its audio published (engine.md,
# Turn timing). The smoke run is one seed of rung 4's cases, both geometries, under PTT.
add_executable(render_bound render_bound/jobs.cpp render_bound/main.cpp)
target_include_directories(render_bound PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(render_bound PRIVATE ultra_audio ultra_engine ultra_rx ultra_tx)
ultra_apply_standards(render_bound)
add_test(NAME render_bound_smoke COMMAND render_bound --seeds 1 --rung 4 --keying ptt)
add_test(NAME render_bound_refuses_an_odd_option COMMAND render_bound --seeds)
add_test(NAME render_bound_refuses_a_rung_not_in_the_catalog COMMAND render_bound --rung 14)
add_test(NAME render_bound_refuses_an_empty_selection COMMAND render_bound --geometry narrow --rung 1)
set_tests_properties(render_bound_refuses_an_odd_option render_bound_refuses_a_rung_not_in_the_catalog
                     render_bound_refuses_an_empty_selection PROPERTIES WILL_FAIL TRUE)

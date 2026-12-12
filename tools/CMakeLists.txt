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

# Each test executable is one module's tests, built from tests/<module>/*.cpp and linked to that
# module; the standards checker runs as a test too, on the tree and on its own planted breaches.

find_package(Python3 REQUIRED COMPONENTS Interpreter)

function(ultra_module_tests module)
  file(GLOB sources CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${module}/*.cpp)
  if(NOT sources)
    return()
  endif()
  add_executable(test_${module} ${CMAKE_CURRENT_SOURCE_DIR}/test_main.cpp ${sources})
  target_include_directories(test_${module} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(test_${module} PRIVATE ultra_${module})
  # The simulator stands in for the radio and the air in any module's tests (SPEC: sim, tests only).
  if(NOT module STREQUAL "sim" AND TARGET ultra_sim)
    target_link_libraries(test_${module} PRIVATE ultra_sim)
  endif()
  # A module's tests take their input from the shipped module that makes it, never a copy of it.
  foreach(source IN LISTS ULTRA_TEST_SOURCES_${module})
    target_link_libraries(test_${module} PRIVATE ultra_${source})
  endforeach()
  ultra_apply_standards(test_${module})
  if(ULTRA_SANITIZE OR ULTRA_TSAN OR ULTRA_SANITIZER_SIZED)
    target_compile_definitions(test_${module} PRIVATE ULTRA_SANITIZER_SIZED=1)
  endif()
  # The regular tests: as shards, or as one job (--shard 0/1); the bare executable runs every test,
  # the isolated ones too, so no ctest job runs it.
  if(DEFINED ULTRA_TEST_SHARDS_${module})
    math(EXPR last "${ULTRA_TEST_SHARDS_${module}} - 1")
    foreach(shard RANGE ${last})
      add_test(NAME ${module}_${shard} COMMAND test_${module} --shard
                                                ${shard}/${ULTRA_TEST_SHARDS_${module}})
      if(ULTRA_SHARD_TIMEOUT_${module})
        set_tests_properties(${module}_${shard}
                             PROPERTIES TIMEOUT ${ULTRA_SHARD_TIMEOUT_${module}})
      endif()
    endforeach()
  else()
    add_test(NAME ${module} COMMAND test_${module} --shard 0/1)
  endif()
  # The module's isolated tests (ULTRA_ISOLATED_TEST), never in a shard: a hang fails within the
  # job's minute (all of the module's isolated tests together), not at ctest's default while
  # holding a shard. The job is given the module's list below, and fails unless the module
  # registers exactly those as isolated (none: the module has none).
  add_test(NAME ${module}_isolated COMMAND test_${module} --isolated ${ULTRA_ISOLATED_TESTS_${module}})
  # A job whose every test skipped (ultra::test::skip) is reported as not run, not passed.
  set_tests_properties(${module}_isolated PROPERTIES SKIP_RETURN_CODE 77)
  # A module whose isolated tests run threads (tests/workers.hpp) reserves that many processors and
  # gives them its own timeout; every other isolated job is one thread, a minute.
  if(DEFINED ULTRA_TEST_WORKERS_${module})
    target_compile_definitions(test_${module} PRIVATE
                               ULTRA_TEST_WORKERS=${ULTRA_TEST_WORKERS_${module}})
    set_tests_properties(${module}_isolated PROPERTIES PROCESSORS ${ULTRA_TEST_WORKERS_${module}}
                                                       TIMEOUT ${ULTRA_ISOLATED_TIMEOUT_${module}})
  else()
    set_tests_properties(${module}_isolated PROPERTIES TIMEOUT 60)
  endif()
endfunction()

# The slowest modules run as shards, test i in shard i mod N, so ctest runs them in parallel: their
# tests run whole air sessions through the simulator, minutes each under the thread sanitizer. tx's
# run their OFDM key-downs through the full limiter and band filter, too long for one job in a debug
# or sanitizer build.
set(ULTRA_TEST_SHARDS_rx 8)
# Sixty-four: hosted Linux and Windows Debug take 1.8 to 2.8 times a Mac's Debug time, and at
# thirty-two the longest engine shard ran into the 3,900 s timeout below with its tests still
# passing. Timed test by test (Mac Debug, 19,300 s in all) the longest shard is 1,463 s at
# thirty-two. At sixty-four it is 1,319 s, and 941 s with the redials of test_two_bands.cpp one
# test each: a long test shares its shard with whatever falls there, so a long loop of calls is
# better as a test a call.
set(ULTRA_TEST_SHARDS_engine 64)
set(ULTRA_SHARD_TIMEOUT_engine 3900)
set(ULTRA_TEST_SHARDS_phy 8)
set(ULTRA_TEST_SHARDS_tx 8)
# monitor's run whole calls between two stations, heard by a third.
set(ULTRA_TEST_SHARDS_monitor 8)
# app's run whole calls between two controllers.
set(ULTRA_TEST_SHARDS_app 4)
# sync's cut-chirp grids stream every cut of both sweeps through a detector, both geometries.
set(ULTRA_TEST_SHARDS_sync 4)

# Each module's isolated tests, by name; a module not listed has none. Named here, not scanned from
# the sources: a scan of the sources misses a test registered from a header, an indented one or one
# through another macro, counts one in a comment or a disabled #if, and goes stale until cmake
# re-runs. An edit here re-runs cmake.
set(ULTRA_ISOLATED_TESTS_phy aMalformedDifferenceGivesNoReading)
# tx's threaded measurements (the clip and band tables, the mask ensembles, the robust clip): on 8
# reserved workers, never beside a shard's thread count.
set(ULTRA_ISOLATED_TESTS_tx theWideTablesAreTheRulesPick theNarrowTablesAreTheRulesPick
                            theWidePicksKeepTheMaskOnALargeEnsemble
                            theNarrowPicksKeepTheMaskOnALargeEnsemble
                            theHeldPowersAreClipEffects theRobustClipIsTheRulesPick
                            everyRobustClipKeepsTheMask)
set(ULTRA_TEST_WORKERS_tx 8)
# engine's real-time stream tests (test_station_stream_threads.cpp): two threaded stations, each a
# receiver and a control thread, and the cards' thread. Measured on the Windows desktop (Release):
# the job takes 99 s; a build outside the stations' declarations (Debug: a frame renders slower
# than declared) only measures the machine, about 70 s, and skips. Six times the longest.
set(ULTRA_ISOLATED_TESTS_engine aThreadedStallStopsOneBurstAndTheStationLearnsItInRealTime
                                aStalledLaterMemberLeavesTheBurstOnTime)
set(ULTRA_TEST_WORKERS_engine 5)
set(ULTRA_ISOLATED_TIMEOUT_engine 600)
# rig's bounds on a command, on the wall clock.
set(ULTRA_ISOLATED_TESTS_rig noCommandTakesASecond settingTheModeTakesUnderASecond
    aHangingAnswerLeavesTheReleaseItsTime aRadioTooSlowToAnswerInTimeIsNotAsked
                             aReadIsNotCountedAsAKeyCommand
                             aReleaseIsRetriedUntilTheRigctldIsBack)
# Three times the longest measured: the optimized gate's job alone on 8 workers took 1,129 s on the
# Linux builder (gcc Release; the narrow tables 680 s of it). Debug and sanitizer builds skip the
# table re-derivations and read a sixteenth of one rung's ensemble, so they finish far inside it.
set(ULTRA_ISOLATED_TIMEOUT_tx 3400)

# phy's DPSK decode thresholds decode its frames through fec's codec; its spread modem's under wire's
# CRC too, read at the spans sync's chirp leaves.
set(ULTRA_TEST_SOURCES_phy fec wire sync)
# rx's tests receive frames as tx builds them (peak control included).
set(ULTRA_TEST_SOURCES_rx tx)
# sync's chirp-gap test reads tx's key-down (its band filter's tails in the gaps) through rx's
# analytic filter; its LTS search tests add sim's portable noise.
set(ULTRA_TEST_SOURCES_sync tx rx sim)
# app's test what its window does, without one.
set(ULTRA_TEST_SOURCES_app desk)

foreach(module IN LISTS ULTRA_MODULE_ORDER)
  if(TARGET ultra_${module})
    ultra_module_tests(${module})
  endif()
endforeach()

# monitor's listen to the sweeps' stations on the simulated air.
if(TARGET test_monitor)
  target_link_libraries(test_monitor PRIVATE sweep_common)
endif()
if(TARGET test_rig)
  target_link_libraries(test_rig PRIVATE ultra_hamlib)  # its own names for the settings
  ultra_ship_hamlib(test_rig)
  if(ULTRA_SANITIZE)
    target_sources(test_rig PRIVATE rig_leaks.cpp)  # what Hamlib itself never frees
  endif()
endif()
# app's keep a radio on CAT, by rig's fake of one.
if(TARGET test_app)
  target_sources(test_app PRIVATE rig/fake_rigctld.cpp)
  ultra_ship_hamlib(test_app)
endif()

find_package(Threads REQUIRED)
foreach(threaded IN ITEMS phy tx)
  if(TARGET test_${threaded})
    target_link_libraries(test_${threaded} PRIVATE Threads::Threads)
  endif()
endforeach()

# The window's main states, drawn in memory over simulated stations.
if(TARGET ultra_window)
  add_executable(gui_pictures ${CMAKE_CURRENT_SOURCE_DIR}/gui/pictures.cpp
                              ${CMAKE_CURRENT_SOURCE_DIR}/gui/monitor_pictures.cpp
                              ${CMAKE_CURRENT_SOURCE_DIR}/gui/operator_pictures.cpp
                              ${CMAKE_CURRENT_SOURCE_DIR}/gui/radio_pictures.cpp
                              ${CMAKE_CURRENT_SOURCE_DIR}/gui/settings_pictures.cpp
                              ${CMAKE_CURRENT_SOURCE_DIR}/rig/fake_rigctld.cpp)
  target_include_directories(gui_pictures PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(gui_pictures PRIVATE ultra_window ultra_sim)
  ultra_apply_standards(gui_pictures)
  ultra_ship_hamlib(gui_pictures)
  add_test(NAME gui_pictures COMMAND gui_pictures usual)
  add_test(NAME gui_pictures_least COMMAND gui_pictures least)
  add_test(NAME gui_pictures_double COMMAND gui_pictures double)
  if(ULTRA_TSAN)
    set_property(
      TEST gui_pictures gui_pictures_least gui_pictures_double
      APPEND
      PROPERTY ENVIRONMENT
               "TSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/gui/system_locks.tsan")
  endif()
  # The log's clicks and keys, with neither window nor renderer.
  add_executable(gui_clicks ${CMAKE_CURRENT_SOURCE_DIR}/gui/clicks.cpp)
  target_include_directories(gui_clicks PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(gui_clicks PRIVATE ultra_window ultra_sim)
  ultra_apply_standards(gui_clicks)
  ultra_ship_hamlib(gui_clicks)
  add_test(NAME gui_clicks COMMAND gui_clicks)
endif()

# The runner's selection on its own fixture (tests/runner): which tests each mode runs, how often,
# and that a misspelt --only name, a malformed shard or a wrong isolated list fails.
add_executable(test_runner_fixture ${CMAKE_CURRENT_SOURCE_DIR}/test_main.cpp
                                   ${CMAKE_CURRENT_SOURCE_DIR}/runner/fixture.cpp)
target_include_directories(test_runner_fixture PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
ultra_apply_standards(test_runner_fixture)
add_test(NAME test_runner_selects
         COMMAND ${CMAKE_COMMAND} -DFIXTURE=$<TARGET_FILE:test_runner_fixture> -P
                 ${CMAKE_CURRENT_SOURCE_DIR}/runner/check_runner.cmake)
set_tests_properties(test_runner_selects PROPERTIES TIMEOUT 60)

add_test(NAME standards
         COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/check_standards.py
                 --root ${CMAKE_SOURCE_DIR})
add_test(NAME standards_self_test
         COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/check_standards.py --self-test)
add_test(NAME packaging
         COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/packaging/test_packaging.py)

# The host's TNC: its parser, session and sockets over simulated stations (tests/tnc).
if(TARGET ultra_host)
  add_executable(test_host test_main.cpp tnc/test_changes.cpp tnc/test_commands.cpp
                           tnc/test_connections.cpp tnc/test_lines.cpp tnc/test_monitor.cpp
                           tnc/test_program.cpp tnc/test_received.cpp tnc/test_replies.cpp tnc/test_server.cpp
                           tnc/test_session_calls.cpp tnc/test_session_endings.cpp)
  add_executable(tnc_pair tnc/pair_program.cpp)
  foreach(program IN ITEMS test_host tnc_pair)
    target_include_directories(${program} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
                                                  ${CMAKE_CURRENT_SOURCE_DIR}/app)
    target_link_libraries(${program} PRIVATE ultra_host ultra_sim)
    ultra_apply_standards(${program})
    ultra_ship_hamlib(${program})
  endforeach()
  foreach(shard RANGE 3)
    add_test(NAME tnc_${shard} COMMAND test_host --shard ${shard}/4)
  endforeach()
  # The driver of a real host's transcripts, over TCP to two simulated stations.
  function(ultra_host_transcript name)
    add_test(NAME tnc_live_${name}
             COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/tnc/run_pair.py
                     $<TARGET_FILE:tnc_pair> ${ARGN})
    set_tests_properties(tnc_live_${name} PROPERTIES TIMEOUT 1800)
  endfunction()
  ultra_host_transcript(idle)
  ultra_host_transcript(cancel --cancel)
  ultra_host_transcript(wide --with-peer --bandwidth 2300)
  ultra_host_transcript(wide_label --with-peer --bandwidth 2750)
  ultra_host_transcript(narrow_ask --with-peer --bandwidth 500 --ask)
  ultra_host_transcript(abort_queued --with-peer --abort-queued)
  ultra_host_transcript(listen_after_abort --with-peer --listen-after-abort)
  ultra_host_transcript(ask_after_abort --with-peer --listen-after-abort --bandwidth 500 --ask)
endif()

# The program itself, with a reader of its output that is gone or stuck.
if(TARGET ultra_tnc)
  add_test(NAME tnc_program
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/tnc/test_program.py
                   $<TARGET_FILE:ultra_tnc> $<TARGET_FILE:station_live>)
  set_tests_properties(tnc_program PROPERTIES TIMEOUT 120)
endif()

# Check the host transcript reader without a radio, an open port or a running station.
add_test(NAME tnc_transcripts
         COMMAND ${Python3_EXECUTABLE} -I -B -m unittest discover
                 -s ${CMAKE_CURRENT_SOURCE_DIR}/tnc -p test_transcripts.py)

# Standalone build. Keep the baseline outside this source tree and use a separate build tree.
# cmake -S docs/study/parity/headless -B <build> -DULTRA_V1_SOURCE_DIR=<v1> -DCMAKE_BUILD_TYPE=Release
# cmake --build <build> --config Release --target test_call_bandwidth --parallel 2
cmake_minimum_required(VERSION 3.20)
project(UltraParityStation VERSION 0.6.4.5 LANGUAGES C CXX)

set(ULTRA_V1_SOURCE_DIR "" CACHE PATH "ProjectUltra v1 source at c683e31b")
if(NOT ULTRA_V1_SOURCE_DIR OR NOT EXISTS "${ULTRA_V1_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "Set ULTRA_V1_SOURCE_DIR to the external v1 source root at c683e31b")
endif()
file(REAL_PATH "${ULTRA_V1_SOURCE_DIR}" baseline)
cmake_path(IS_PREFIX baseline "${CMAKE_BINARY_DIR}" NORMALIZE inside_baseline)
if(inside_baseline OR CMAKE_BINARY_DIR STREQUAL CMAKE_SOURCE_DIR)
  message(FATAL_ERROR "Choose a separate build directory outside the sources")
endif()

include(station_sources.cmake)
find_package(Threads REQUIRED)

# Diagnostics read the baseline's build-info header. Generate both headers in the build
# directory, using the frozen source identity checked by station_sources.cmake.
set(ULTRA_GIT_COMMIT "c683e31b24c18728726695bb05504a27a95aa70a")
string(SUBSTRING "${ULTRA_GIT_COMMIT}" 0 12 ULTRA_GIT_COMMIT_SHORT)
set(ULTRA_GIT_DIRTY_BOOL false)
set(ULTRA_RELEASE_TAG "")
set(ULTRA_BUILD_OS "${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
set(ULTRA_BUILD_TIME_UTC "2026-12-12T13:11:52Z") # baseline commit time
foreach(header IN ITEMS version build_info)
  configure_file("${baseline}/include/ultra/${header}.hpp.in"
                 "generated/include/ultra/${header}.hpp" @ONLY)
endforeach()

add_library(v1_station STATIC ${station_sources})
# Keep the modem and bundled C symbols local when a study links them into a shared adapter.
set_target_properties(v1_station PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
)
target_compile_features(v1_station PUBLIC cxx_std_20)
target_include_directories(v1_station PUBLIC
  "${CMAKE_CURRENT_BINARY_DIR}/generated/include"
  "${baseline}/include"
  "${baseline}/src"
  "${baseline}/src/ota_channel_core"
  "${baseline}/thirdparty"
)
target_link_libraries(v1_station PUBLIC Threads::Threads)
if(WIN32)
  target_compile_definitions(v1_station PUBLIC WIN32_LEAN_AND_MEAN NOMINMAX NOGDI)
endif()
if(MSVC)
  # Match the empty definition used by the subset of baseline sources that define it.
  target_compile_definitions(v1_station PUBLIC _USE_MATH_DEFINES=)
  target_compile_options(v1_station PUBLIC /utf-8)
  target_compile_options(v1_station PRIVATE /wd4244 /wd4267)
endif()

# A link check for the stock synchronous station. No tests run as part of the build.
add_executable(test_call_bandwidth "${baseline}/tests/test_call_bandwidth.cpp")
target_link_libraries(test_call_bandwidth PRIVATE v1_station)

# Keep v1's C++ symbols out of the executable containing v2's sim::Air.
add_library(v1_adapter SHARED v1_adapter.cpp)
target_compile_definitions(v1_adapter PRIVATE ULTRA_V1_BUILD)
target_link_libraries(v1_adapter PRIVATE v1_station)
set_target_properties(v1_adapter PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(v1_adapter PRIVATE -Wl,--no-undefined -Wl,--exclude-libs,ALL)
endif()

enable_testing()
add_executable(test_adapter test_adapter.cpp)
target_compile_features(test_adapter PRIVATE cxx_std_20)
target_link_libraries(test_adapter PRIVATE v1_adapter)
add_test(NAME adapter_clock COMMAND test_adapter)

# Only the frozen transmitter belongs in this fixture, never the v2 libraries.
add_executable(test_v1_ledger test_v1_ledger.cpp)
target_link_libraries(test_v1_ledger PRIVATE v1_station)
add_test(NAME v1_ledger COMMAND test_v1_ledger)

# Every session a false tone answer can name, on the station itself (v1_adapter.cpp is part of it).
add_executable(test_false_answer test_false_answer.cpp)
target_compile_definitions(test_false_answer PRIVATE ULTRA_V1_BUILD)
target_link_libraries(test_false_answer PRIVATE v1_station)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(answers "${CMAKE_CURRENT_BINARY_DIR}/false-answers")
add_test(NAME v1_false_answer_clear COMMAND ${CMAKE_COMMAND} -E rm -rf ${answers})
set_tests_properties(v1_false_answer_clear PROPERTIES FIXTURES_SETUP false_answers)
# 17 constellations at 7 rates, a message and a file each.
foreach(shard RANGE 7)
  add_test(NAME v1_false_answer_${shard} COMMAND test_false_answer ${answers} ${shard} 8 60 7)
  set_tests_properties(v1_false_answer_${shard} PROPERTIES
    FIXTURES_SETUP false_calls FIXTURES_REQUIRED false_answers)
endforeach()
add_test(NAME v1_false_answer_read COMMAND ${Python3_EXECUTABLE} -B
  ${CMAKE_CURRENT_SOURCE_DIR}/check_false_answer.py ${answers} 238)
set_tests_properties(v1_false_answer_read PROPERTIES FIXTURES_REQUIRED false_calls)

if(TARGET transfer_sweep_calls)
  add_library(v1_card STATIC v1_card.cpp)
  target_link_libraries(v1_card PUBLIC transfer_sweep_calls ultra_tx v1_adapter)
  ultra_apply_standards(v1_card)
  add_executable(test_v1_card test_card.cpp)
  target_link_libraries(test_v1_card PRIVATE v1_card)
  ultra_apply_standards(test_v1_card)
  add_test(NAME v1_card_clock COMMAND test_v1_card)
  add_executable(test_verdict test_verdict.cpp)
  target_link_libraries(test_verdict PRIVATE ultra_base)
  ultra_apply_standards(test_verdict)
  add_test(NAME parity_verdict COMMAND test_verdict)
  add_executable(test_case_contract test_case_contract.cpp)
  target_link_libraries(test_case_contract PRIVATE transfer_sweep_calls)
  ultra_apply_standards(test_case_contract)
  add_test(NAME parity_case_contract COMMAND test_case_contract)
  add_executable(test_observed test_observed.cpp)
  target_link_libraries(test_observed PRIVATE ultra_sim)
  ultra_apply_standards(test_observed)
  add_test(NAME parity_playout COMMAND test_observed)
  add_executable(test_v1_receipt test_v1_receipt.cpp)
  target_link_libraries(test_v1_receipt PRIVATE ultra_base)
  ultra_apply_standards(test_v1_receipt)
  set(receipts "${CMAKE_CURRENT_BINARY_DIR}/v1-receipts")
  file(GENERATE OUTPUT "${receipts}/sample.bin" CONTENT "WX")
  file(GENERATE OUTPUT "${receipts}/other.bin" CONTENT "WX")
  add_test(NAME v1_receipt COMMAND test_v1_receipt "${receipts}")
  add_executable(test_parity_v2_audit test_v2_audit.cpp test_v2_burst.cpp test_batch_audit.cpp test_batch_call.cpp v2_call.cpp
                 "${CMAKE_SOURCE_DIR}/tests/test_main.cpp")
  target_include_directories(test_parity_v2_audit PRIVATE "${CMAKE_SOURCE_DIR}/tests")
  target_link_libraries(test_parity_v2_audit PRIVATE transfer_sweep_calls)
  ultra_apply_standards(test_parity_v2_audit)
  add_test(NAME parity_v2_audit COMMAND test_parity_v2_audit)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME parity_evidence
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/test_evidence.py)
  add_test(NAME parity_compare
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/test_compare.py)
  add_test(NAME parity_compare_batch
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/test_compare_batch.py)
  add_test(NAME parity_run_plan
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/test_run_plan.py)
  add_test(NAME parity_v1_evidence
           COMMAND ${Python3_EXECUTABLE} -I -B ${CMAKE_CURRENT_SOURCE_DIR}/test_v1_evidence.py)
  add_executable(parity_call main.cpp v1_call.cpp v2_call.cpp)
  target_link_libraries(parity_call PRIVATE v1_card)
  ultra_apply_standards(parity_call)
endif()

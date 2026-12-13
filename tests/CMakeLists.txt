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
  # The regular tests: as shards, or as one job (--shard 0/1); the bare executable runs every test,
  # the isolated ones too, so no ctest job runs it.
  if(DEFINED ULTRA_TEST_SHARDS_${module})
    math(EXPR last "${ULTRA_TEST_SHARDS_${module}} - 1")
    foreach(shard RANGE ${last})
      add_test(NAME ${module}_${shard} COMMAND test_${module} --shard
                                                ${shard}/${ULTRA_TEST_SHARDS_${module}})
    endforeach()
  else()
    add_test(NAME ${module} COMMAND test_${module} --shard 0/1)
  endif()
  # The module's isolated tests (ULTRA_ISOLATED_TEST), never in a shard: a hang fails within the
  # job's minute (all of the module's isolated tests together), not at ctest's default while
  # holding a shard. The job is given the count its sources register, so it fails if one goes
  # missing (re-run cmake after adding or removing one).
  set(isolated 0)
  foreach(source IN LISTS sources)
    file(STRINGS ${source} registered REGEX "^ULTRA_ISOLATED_TEST\\(")
    list(LENGTH registered n)
    math(EXPR isolated "${isolated} + ${n}")
  endforeach()
  add_test(NAME ${module}_isolated COMMAND test_${module} --isolated ${isolated})
  set_tests_properties(${module}_isolated PROPERTIES TIMEOUT 60)
endfunction()

# The slowest modules run as shards, test i in shard i mod N, so ctest runs them in parallel: their
# tests run whole air sessions through the simulator, minutes each under the thread sanitizer.
set(ULTRA_TEST_SHARDS_rx 8)
set(ULTRA_TEST_SHARDS_engine 4)
set(ULTRA_TEST_SHARDS_phy 8)

# rx's tests receive frames as tx builds them (peak control included).
set(ULTRA_TEST_SOURCES_rx tx)

foreach(module IN LISTS ULTRA_MODULE_ORDER)
  if(TARGET ultra_${module})
    ultra_module_tests(${module})
  endif()
endforeach()

# The runner's selection on its own fixture (tests/runner): which tests each mode runs, how often,
# and that a misspelt --only name or a wrong isolated count fails.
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

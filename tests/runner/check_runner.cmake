# The test runner's selection (tests/check.hpp, tests/test_main.cpp) on its fixture: two regular
# tests and an isolated one between them. Bare, every test runs once; --shard runs the regular
# tests only, each in exactly one of a run's shards; --isolated NAME... runs the isolated test only
# and fails unless the names are exactly the isolated tests registered. --check-isolated checks
# the same list without running anything. --only runs a named test,
# isolated or not, and fails on an unknown name; a malformed shard is a usage error.

# Runs the fixture with ARGN, requires exit code `code` and appends its output to `out_var`.
function(run code out_var)
  execute_process(COMMAND ${FIXTURE} ${ARGN} OUTPUT_VARIABLE out ERROR_VARIABLE err
                  RESULT_VARIABLE result)
  if(NOT result EQUAL code)
    message(FATAL_ERROR "fixture ${ARGN}: exit ${result}, expected ${code}\n${out}${err}")
  endif()
  set(${out_var} "${${out_var}}${out}" PARENT_SCOPE)
endfunction()

# Requires the tests' PASS lines in `text` to number first, between and second.
function(expect label text first between second)
  foreach(pair "regularFirst;${first}" "isolatedBetween;${between}" "regularSecond;${second}")
    list(GET pair 0 name)
    list(GET pair 1 want)
    string(REGEX MATCHALL "PASS ${name}\n" hits "${text}")
    list(LENGTH hits n)
    if(NOT n EQUAL want)
      message(FATAL_ERROR "${label}: ${name} ran ${n} times, expected ${want}\n${text}")
    endif()
  endforeach()
endfunction()

run(0 bare)
expect("bare" "${bare}" 1 1 1)
run(0 one --shard 0/1)
expect("--shard 0/1" "${one}" 1 0 1)
run(0 halves --shard 0/2)
run(0 halves --shard 1/2)
expect("--shard 0/2 and 1/2" "${halves}" 1 0 1)
run(0 first_half --shard 0/2)
expect("--shard 0/2" "${first_half}" 1 0 0)
run(0 isolated --isolated isolatedBetween)
expect("--isolated isolatedBetween" "${isolated}" 0 1 0)
# The isolated test unlisted (or a module whose list is empty gaining one): fails.
run(1 unlisted --isolated)
# Listed but registered regular (a reclassified marker), or not registered at all: fails.
run(1 regular --isolated isolatedBetween regularFirst)
# The same count, another name (a swapped test): fails.
run(1 swapped --isolated noSuchTest)
# Listed twice: fails.
run(1 twice --isolated isolatedBetween isolatedBetween)
# A split job checks the complete registry once and leaves execution to --only jobs.
run(0 checked --check-isolated isolatedBetween)
run(1 checked --check-isolated)
run(1 checked --check-isolated isolatedBetween regularFirst)
run(1 checked --check-isolated noSuchTest)
run(1 checked --check-isolated isolatedBetween isolatedBetween)
expect("--check-isolated" "${checked}" 0 0 0)
run(0 named --only isolatedBetween)
expect("--only isolatedBetween" "${named}" 0 1 0)
run(1 unknown --only noSuchTest)
foreach(shard "-0/1" "0/1x" "1/1" "0/0" "0/10000" "+0/1" "0" "/1")
  run(2 malformed --shard ${shard})
endforeach()
run(2 bare_only --only)

# The timing columns hold the advance the grid read with and the lock error. Each run writes its
# frames' lines, run id dropped, to the named variable.
function(timing_run out)
  file(REMOVE "${FILE}")
  execute_process(COMMAND ${TOOL} --frames 2 --outcomes "${FILE}" ${ARGN}
                  RESULT_VARIABLE code OUTPUT_QUIET ERROR_VARIABLE err TIMEOUT 90)
  if(NOT code EQUAL 0)
    message(FATAL_ERROR "timing run ${ARGN}: exit ${code}\n${err}")
  endif()
  file(STRINGS "${FILE}" lines)
  list(SUBLIST lines 1 2 rows)
  set(kept "")
  foreach(line IN LISTS rows)
    # One match, not REGEX REPLACE: CMake anchors ^ again after each replacement.
    string(REGEX MATCH "^[^,]*,(.*)$" whole "${line}")
    list(APPEND kept "${CMAKE_MATCH_1}")
  endforeach()
  set(${out} "${kept}" PARENT_SCOPE)
endfunction()
# Field `index` (run id dropped: rung 0, advance 6, lock_error 7, tx 10, decoded 13) of both frames of
# the run held in the variable named `rows`.
function(fields out rows index)
  set(values "")
  foreach(row IN LISTS ${rows})
    string(REPLACE "," ";" cells "${row}")
    list(GET cells ${index} value)
    list(APPEND values ${value})
  endforeach()
  set(${out} "${values}" PARENT_SCOPE)
endfunction()

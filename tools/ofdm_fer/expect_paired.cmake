# paired_outcomes.py on crafted outcomes: two arms over two seeds at two SNRs pair into their
# settings and one pool, each row checked whole and literally; the arms reversed swap the one-arm
# columns and the sign; a frame given twice, a frame one arm lacks, another header and a binary
# field other than 0 or 1 are refused (exit 1, naming the file and line); a bad command line is a
# usage error (exit 2).
#   cmake -DPYTHON=<python3> -DSCRIPT=<paired_outcomes.py> -DDIR=<scratch dir> -P this
set(header
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,snr_db,seed,decoded,residual_read")
set(setting "5,wide,good,none,7.3,8,0,0,design")
function(lines out)
  set(text "${header}\n")
  foreach(line IN LISTS ARGN)
    string(APPEND text "${line}\n")
  endforeach()
  file(WRITE ${DIR}/${out}.csv "${text}")
endfunction()
function(expect code name)
  execute_process(COMMAND ${PYTHON} -I ${SCRIPT} ${ARGN} RESULT_VARIABLE result
                  OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(NOT result EQUAL code)
    message(FATAL_ERROR "${name}: exit ${result}, expected ${code}\n${out}${err}")
  endif()
  set(output "${out}" PARENT_SCOPE)
  set(errors "${err}" PARENT_SCOPE)
endfunction()
# Each row must be a whole line of the output, character for character (no regex: a table's |
# is an alternation to MATCHES).
function(expect_rows name)
  foreach(row IN LISTS ARGN)
    string(FIND "\n${output}" "\n${row}\n" at)
    if(at EQUAL -1)
      message(FATAL_ERROR "${name}: no line '${row}' in\n${output}")
    endif()
  endforeach()
endfunction()
file(MAKE_DIRECTORY ${DIR})
# a decodes all four frames; b loses seed 2 at 10 dB: one frame "a only".
lines(good "r1,${setting},a,10,1,1,0" "r1,${setting},a,10,2,1,0" "r1,${setting},a,12,1,1,0"
      "r1,${setting},a,12,2,1,0" "r2,${setting},b,10,1,1,0" "r2,${setting},b,10,2,0,0"
      "r2,${setting},b,12,1,1,0" "r2,${setting},b,12,2,1,0" "r3,${setting},c,10,1,0,0")
expect(0 good --arms a b ${DIR}/good.csv)
expect_rows(good "| 5 | wide | good | none | 7.3 | 8 | 0 | 0 | design | 10 | 2 | 1 | 1 | 0 | 0 |"
            "| 5 | wide | good | none | 7.3 | 8 | 0 | 0 | design | 12 | 2 | 2 | 0 | 0 | 0 |"
            "| wide | good | none | 7.3 | 0 | 0 | design | 4 | 2 | 1 | 0 | +25.00 pp | -17.44 to +67.44 | +0.00 to +50.00 |")
expect(0 reversed --arms b a ${DIR}/good.csv)
expect_rows(reversed "| 5 | wide | good | none | 7.3 | 8 | 0 | 0 | design | 10 | 2 | 1 | 0 | 1 | 0 |"
            "| wide | good | none | 7.3 | 0 | 0 | design | 4 | 2 | 0 | 1 | -25.00 pp | -67.44 to +17.44 | -50.00 to +0.00 |")
# Arms read at another timing are other frames, never paired (Codex: a truth arm at the default
# advance 48 and a residual arm at 4, both 8 samples late, booked a timing effect as the noise
# estimator's): another advance, or another lock error alone, leaves each arm's frame unmatched.
# The same timing pairs.
lines(other_advance "r1,5,narrow,good,none,7.3,6,48,8,design,a,10,1,1,0"
      "r2,5,narrow,good,none,7.3,6,4,8,design,b,10,1,1,0")
expect(1 other_advance --arms a b ${DIR}/other_advance.csv)
lines(other_lock "r1,5,wide,good,none,7.3,8,0,8,design,a,10,1,1,0"
      "r2,5,wide,good,none,7.3,8,0,16,design,b,10,1,1,0")
expect(1 other_lock --arms a b ${DIR}/other_lock.csv)
lines(same_timing "r1,5,narrow,good,none,7.3,6,48,8,design,a,10,1,1,0"
      "r2,5,narrow,good,none,7.3,6,48,8,design,b,10,1,0,0")
expect(0 same_timing --arms a b ${DIR}/same_timing.csv)
lines(twice "r1,${setting},a,10,1,1,0" "r1,${setting},a,10,1,1,0" "r2,${setting},b,10,1,1,0")
expect(1 twice --arms a b ${DIR}/twice.csv)
lines(unmatched "r1,${setting},a,10,1,1,0" "r1,${setting},a,10,2,1,0" "r2,${setting},b,10,1,1,0")
expect(1 unmatched --arms a b ${DIR}/unmatched.csv)
file(WRITE ${DIR}/old.csv "rung,geometry,channel,if_filter,noise,snr_db,seed,decoded\n")
expect(1 old_header --arms a b ${DIR}/old.csv)
lines(short "r1,${setting},a,10,1,1")
expect(1 short_line --arms a b ${DIR}/short.csv)
expect(2 no_arms ${DIR}/good.csv)
expect(2 same_arm --arms a a ${DIR}/good.csv)
foreach(value "" "2")
  lines(bad "r1,${setting},a,10,1,1,0" "r2,${setting},b,10,1,${value},0")
  expect(1 "decoded '${value}'" --arms a b ${DIR}/bad.csv)
  string(FIND "${errors}" "bad.csv:3: decoded '${value}'" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "decoded '${value}': the error names no file and line: ${errors}")
  endif()
endforeach()

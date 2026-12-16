# paired_outcomes.py on crafted outcomes: two arms over two seeds at two SNRs pair into their
# settings and one pool, each row checked whole and literally; the arms reversed swap the one-arm
# columns and the sign; a frame given twice, a frame one arm lacks, another header and a binary
# field other than 0 or 1 are refused (exit 1, naming the file and line); the output names the
# resampler's state (--state, default 68801); a bad command line is a usage error (exit 2).
#   cmake -DPYTHON=<python3> -DSCRIPT=<paired_outcomes.py> -DDIR=<scratch dir> -P this
set(header
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,snr_db,seed,decoded,residual_read")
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
# Each row a line's start (the rest computed, not derived by hand).
function(expect_prefixes name)
  foreach(row IN LISTS ARGN)
    string(FIND "\n${output}" "\n${row}" at)
    if(at EQUAL -1)
      message(FATAL_ERROR "${name}: no line starting '${row}' in\n${output}")
    endif()
  endforeach()
endfunction()
file(MAKE_DIRECTORY ${DIR})
# a decodes all four frames; b loses seed 2 at 10 dB: one frame "a only".
lines(good "r1,${setting},a,phy,10,1,1,0" "r1,${setting},a,phy,10,2,1,0" "r1,${setting},a,phy,12,1,1,0"
      "r1,${setting},a,phy,12,2,1,0" "r2,${setting},b,phy,10,1,1,0" "r2,${setting},b,phy,10,2,0,0"
      "r2,${setting},b,phy,12,1,1,0" "r2,${setting},b,phy,12,2,1,0" "r3,${setting},c,phy,10,1,0,0")
expect(0 good --arms a b ${DIR}/good.csv)
expect_rows(good "| 5 | wide/cp96 | good | none | 7.3 | 8 | 0 | 0 | design | phy | 10 | 2 | 1 | 1 | 0 | 0 |"
            "| 5 | wide/cp96 | good | none | 7.3 | 8 | 0 | 0 | design | phy | 12 | 2 | 2 | 0 | 0 | 0 |"
            "| wide/cp96 | good | none | 7.3 | 0 | 0 | design | phy | 4 | 2 | 1 | 0 | +25.00 pp | -17.44 to +67.44 | +0.00 to +50.00 |")
expect(0 reversed --arms b a ${DIR}/good.csv)
expect_rows(reversed "| 5 | wide/cp96 | good | none | 7.3 | 8 | 0 | 0 | design | phy | 10 | 2 | 1 | 0 | 1 | 0 |"
            "| wide/cp96 | good | none | 7.3 | 0 | 0 | design | phy | 4 | 2 | 0 | 1 | -25.00 pp | -67.44 to +17.44 | -50.00 to +0.00 |")
# Arms read at another timing are other frames, never paired (Codex: a truth arm at the default
# advance 48 and a residual arm at 4, both 8 samples late, booked a timing effect as the noise
# estimator's): another advance, or another lock error alone, leaves each arm's frame unmatched.
# The same timing pairs.
lines(other_advance "r1,5,narrow,good,none,7.3,6,48,8,design,a,phy,10,1,1,0"
      "r2,5,narrow,good,none,7.3,6,4,8,design,b,phy,10,1,1,0")
expect(1 other_advance --arms a b ${DIR}/other_advance.csv)
lines(other_lock "r1,5,wide,good,none,7.3,8,0,8,design,a,phy,10,1,1,0"
      "r2,5,wide,good,none,7.3,8,0,16,design,b,phy,10,1,1,0")
expect(1 other_lock --arms a b ${DIR}/other_lock.csv)
# The same seed and advance on unlike prefixes is still two different waveforms.
lines(other_prefix "r1,5,wide,good,none,7.3,8,16,0,design,a,phy,10,1,1,0"
      "r2,5,wide/cp128,good,none,7.3,8,16,0,design,b,phy,10,1,1,0")
expect(1 other_prefix --arms a b ${DIR}/other_prefix.csv)
# Historical prefixes pair with the same explicit prefix, preserving size and clock.
lines(same_prefix "r1,5,wide,good,none,7.3,8,16,0,design,a,phy,10,1,1,0"
      "r2,5,wide/cp96,good,none,7.3,8,16,0,design,b,phy,10,1,1,0"
      "r1,5,narrow,good,none,7.3,6,48,0,design,a,phy,10,1,1,0"
      "r2,5,narrow/cp192,good,none,7.3,6,48,0,design,b,phy,10,1,1,0"
      "r1,5,wide/648/ppm-50,good,none,7.3,8,16,0,design,a,phy,10,1,1,0"
      "r2,5,wide/648/cp96/ppm-50,good,none,7.3,8,16,0,design,b,phy,10,1,1,0")
expect(0 same_prefix --arms a b ${DIR}/same_prefix.csv)
lines(same_timing "r1,5,narrow,good,none,7.3,6,48,8,design,a,phy,10,1,1,0"
      "r2,5,narrow,good,none,7.3,6,48,8,design,b,phy,10,1,0,0")
expect(0 same_timing --arms a b ${DIR}/same_timing.csv)
# Equal seeds from recordings with different origins or tails are separate settings.
foreach(other wide/pre9/post8 wide/pre8/post9 wide)
  lines(interval "r1,5,wide/pre8/post8,awgn,none,7.3,8,0,0,design,residual,plain,10,1,1,0"
                 "r2,5,${other},awgn,none,7.3,8,0,0,design,residual,clip1.3,10,1,1,0")
  expect(1 "different recording ${other}" --arms plain clip1.3 --by tx ${DIR}/interval.csv)
  if(NOT errors MATCHES "frames have no .* outcome")
    message(FATAL_ERROR "different recording accepted or wrong error: ${errors}")
  endif()
endforeach()
lines(twice "r1,${setting},a,phy,10,1,1,0" "r1,${setting},a,phy,10,1,1,0" "r2,${setting},b,phy,10,1,1,0")
expect(1 twice --arms a b ${DIR}/twice.csv)
lines(unmatched "r1,${setting},a,phy,10,1,1,0" "r1,${setting},a,phy,10,2,1,0" "r2,${setting},b,phy,10,1,1,0")
expect(1 unmatched --arms a b ${DIR}/unmatched.csv)
file(WRITE ${DIR}/old.csv "rung,geometry,channel,if_filter,noise,snr_db,seed,decoded\n")
expect(1 old_header --arms a b ${DIR}/old.csv)
# The header with the frames' readings (robust_fer's, ofdm_fer's empty) pairs as the one without:
# the same rows as good.csv; a line of the shorter width under it is refused.
set(plain_header "${header}")
set(header "${header},bit_information,carrier_snr_db")
lines(readings "r1,${setting},a,phy,10,1,1,0,0.41,6.5" "r1,${setting},a,phy,10,2,1,0,," "r1,${setting},a,phy,12,1,1,0,0.52,"
      "r1,${setting},a,phy,12,2,1,0,0.6,9" "r2,${setting},b,phy,10,1,1,0,0.4,6" "r2,${setting},b,phy,10,2,0,0,,"
      "r2,${setting},b,phy,12,1,1,0,0.5,8" "r2,${setting},b,phy,12,2,1,0,0.7,9")
expect(0 readings --arms a b ${DIR}/readings.csv)
expect_rows(readings "| 5 | wide/cp96 | good | none | 7.3 | 8 | 0 | 0 | design | phy | 10 | 2 | 1 | 1 | 0 | 0 |"
            "| 5 | wide/cp96 | good | none | 7.3 | 8 | 0 | 0 | design | phy | 12 | 2 | 2 | 0 | 0 | 0 |")
lines(readings_short "r1,${setting},a,phy,10,1,1,0" "r2,${setting},b,phy,10,1,1,0,0.4,6")
expect(1 readings_short_line --arms a b ${DIR}/readings_short.csv)
set(header "${plain_header}")
lines(short "r1,${setting},a,phy,10,1,1")
expect(1 short_line --arms a b ${DIR}/short.csv)
expect(2 no_arms ${DIR}/good.csv)
expect(2 same_arm --arms a a ${DIR}/good.csv)
foreach(value "" "2")
  lines(bad "r1,${setting},a,phy,10,1,1,0" "r2,${setting},b,phy,10,1,${value},0")
  expect(1 "decoded '${value}'" --arms a b ${DIR}/bad.csv)
  string(FIND "${errors}" "bad.csv:3: decoded '${value}'" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "decoded '${value}': the error names no file and line: ${errors}")
  endif()
endforeach()
# --by tx: the arms are TX values; each noise is its own setting and pool, never mixed. plain loses
# seed 2 at 10 dB under residual, clip1.3 decodes all; under truth both decode all.
set(tx_setting "5,wide,awgn,none,7.3,8,0,0,design")
lines(tx "r1,${tx_setting},residual,plain,10,1,1,0" "r1,${tx_setting},residual,plain,10,2,0,0"
      "r1,${tx_setting},residual,clip1.3,10,1,1,0" "r1,${tx_setting},residual,clip1.3,10,2,1,0"
      "r2,${tx_setting},truth,plain,10,1,1,0" "r2,${tx_setting},truth,plain,10,2,1,0"
      "r2,${tx_setting},truth,clip1.3,10,1,1,0" "r2,${tx_setting},truth,clip1.3,10,2,1,0")
expect(0 by_tx --arms clip1.3 plain --by tx ${DIR}/tx.csv)
expect_rows(by_tx "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | 10 | 2 | 1 | 1 | 0 | 0 |"
            "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | truth | 10 | 2 | 2 | 0 | 0 | 0 |"
            "| wide/cp96 | awgn | none | 7.3 | 0 | 0 | design | residual | 2 | 2 | 1 | 0 | +50.00 pp | -19.30 to +119.30 | +0.00 to +100.00 |")
expect(2 by_another_column --arms clip1.3 plain --by snr_db ${DIR}/tx.csv)
expect(2 by_nothing --arms clip1.3 plain --by)
# phy's SNR (per-carrier Es/N0) and a rendered TX's (PEP over the noise in 3 kHz) never pair, in
# either order: a usage error before any table (Codex on 2601e25b).
expect(2 phy_against_plain --arms phy plain --by tx ${DIR}/tx.csv)
expect(2 clip_against_phy --arms clip1.3 phy --by tx ${DIR}/tx.csv)
# --shift: each curve's 50 % points, B - A, and a seed-block interval. Rung 5: plain FER 4/4,
# 3/4, 1/4 at 6, 8, 10 dB crosses midway in logit between 8 and 10 (9.00), clip 3/4, 1/4, 0
# between 6 and 8 (7.00): -2.00. Rung 6: plain, 3/4 lost at 10 dB, never down to 50 %: its point
# is above 10, so B - A is below 7 - 10 = -3 (Codex on b47adbbc: one side only). Rung 7: plain
# 3/4, 1/4, 3/4 crosses first between 6 and 8 (7.00), as clip: +0.00.
set(shift_rows
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,1,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,2,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,3,0,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,4,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,1,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,2,0,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,3,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,4,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,1,1,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,2,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,3,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,4,0,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,1,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,2,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,3,0,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,4,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,1,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,2,1,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,3,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,4,0,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,1,1,0"
      "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,2,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,3,1,0" "r1,5,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,4,1,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,1,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,2,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,3,0,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,4,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,1,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,2,0,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,3,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,4,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,1,1,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,2,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,3,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,4,0,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,1,1,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,2,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,3,0,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,4,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,1,1,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,2,1,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,3,1,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,4,0,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,1,1,0"
      "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,2,1,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,3,1,0" "r1,6,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,4,1,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,1,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,2,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,3,0,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,6,4,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,1,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,2,1,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,3,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,8,4,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,1,1,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,2,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,3,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,plain,10,4,0,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,1,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,2,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,3,0,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,6,4,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,1,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,2,1,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,3,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,8,4,0,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,1,1,0"
      "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,2,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,3,1,0" "r1,7,wide,awgn,none,7.3,8,0,0,design,residual,clip1.3,10,4,1,0")
lines(shift ${shift_rows})
expect(0 shift --arms plain clip1.3 --by tx --shift ${DIR}/shift.csv)
# The interval is the resample's (the pinned generator): only what the grid forces is pinned. A - B
# beside B - A, positive when clip1.3 needs less. Rung 6's plain never comes down to 50 %: its
# point, and both shifts, are unresolved, never a number; its upper bound is +inf (most draws open
# above, their maxima infinite).
expect_prefixes(shift "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | 9.00 | 7.00 | -2.00 | +2.00 | "
                "| 6 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | unresolved (setup limit) | 7.00 | unresolved (setup limit) | unresolved (setup limit) | "
                "| 7 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | 7.00 | 7.00 | +0.00 | +0.00 | ")
string(REGEX MATCH "\\| 6 \\| wide/cp96 [^\n]*\\| [-+0-9.inf]+ to \\+inf \\|" six "${output}")
if(NOT six)
  message(FATAL_ERROR "shift: rung 6's upper bound is not +inf:\n${output}")
endif()
string(FIND "${output}" "Intervals: nominal 95 %, selection-dependent; not simultaneous." stated)
if(stated EQUAL -1)
  message(FATAL_ERROR "shift: the intervals' statement is missing:\n${output}")
endif()
# --exact: the same points unrounded, in the outcomes' spelling.
expect(0 exact --arms plain clip1.3 --by tx --shift --exact ${DIR}/shift.csv)
expect_prefixes(exact "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | 9 | 7 | -2 | 2 | ")
expect(2 exact_without_shift --arms plain clip1.3 --by tx --exact ${DIR}/shift.csv)
# --fer 0.25: plain's 3/4 at 8 and 1/4 at 10 put its point on 10 exactly, clip1.3's on 8.
expect(0 fer --arms plain clip1.3 --by tx --shift --fer 0.25 ${DIR}/shift.csv)
expect_prefixes(fer "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | 10.00 | 8.00 | -2.00 | +2.00 | ")
string(FIND "${output}" "| plain 25 % dB | clip1.3 25 % dB |" named)
if(named EQUAL -1)
  message(FATAL_ERROR "fer: the columns do not name the 25 % point:\n${output}")
endif()
foreach(bad 0 1 x 0.5x)
  expect(2 "fer ${bad}" --arms plain clip1.3 --by tx --shift --fer ${bad} ${DIR}/shift.csv)
endforeach()
expect(2 fer_without_shift --arms plain clip1.3 --by tx --fer 0.1 ${DIR}/shift.csv)
# --joint: one curve a file on the same seeds. Rung 5's A - B is +2.00, rung 7's +0.00: the mean
# +1.00, its interval from one resample of the seeds in both files.
set(joint_five ${shift_rows})
list(FILTER joint_five INCLUDE REGEX "^r1,5,")
lines(joint_five ${joint_five})
set(joint_seven ${shift_rows})
list(FILTER joint_seven INCLUDE REGEX "^r1,7,")
lines(joint_seven ${joint_seven})
expect(0 joint --arms plain clip1.3 --by tx --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv)
expect_prefixes(joint "| mean of 2 | - | - | - | +1.00 | ")
expect(0 joint_exact --arms plain clip1.3 --by tx --exact --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv)
expect_prefixes(joint_exact "| mean of 2 | - | - | - | 1 | ")
string(FIND "${output}" "Intervals: nominal 95 %, selection-dependent; not simultaneous." stated)
if(stated EQUAL -1)
  message(FATAL_ERROR "joint: the intervals' statement is missing:\n${output}")
endif()
string(FIND "${output}" "Whole seeds resampled from SplitMix64 state 68801." pinned)
if(pinned EQUAL -1)
  message(FATAL_ERROR "joint: the default state (68801) is not named:\n${output}")
endif()
# --state S: a campaign's own registered start, named in the output; the mean (no draw) unchanged.
expect(0 state --arms plain clip1.3 --by tx --state 75101 --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv)
expect_prefixes(state "| mean of 2 | - | - | - | +1.00 | ")
string(FIND "${output}" "Whole seeds resampled from SplitMix64 state 75101." named)
if(named EQUAL -1)
  message(FATAL_ERROR "state: the state is not named:\n${output}")
endif()
foreach(bad -1 1.5 x 18446744073709551616)
  expect(2 "state ${bad}" --arms plain clip1.3 --by tx --state ${bad} --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv)
endforeach()
expect(1 joint_two_curves --arms plain clip1.3 --by tx --joint ${DIR}/shift.csv,${DIR}/joint_seven.csv)
set(joint_fewer ${joint_seven})
list(FILTER joint_fewer EXCLUDE REGEX ",4,[01],0$")
lines(joint_fewer ${joint_fewer})
expect(1 joint_other_seeds --arms plain clip1.3 --by tx --joint ${DIR}/joint_five.csv,${DIR}/joint_fewer.csv)
expect(2 joint_one_file --arms plain clip1.3 --by tx --joint ${DIR}/joint_five.csv)
expect(2 joint_and_files --arms plain clip1.3 --by tx --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv
       ${DIR}/shift.csv)
expect(2 joint_and_shift --arms plain clip1.3 --by tx --shift --joint ${DIR}/joint_five.csv,${DIR}/joint_seven.csv)
# --max-penalty L (Codex on 5e1aca5b): a column "within L" of yes or no; a number, with --shift only.
expect(0 within --arms plain clip1.3 --by tx --shift --max-penalty 0.5 ${DIR}/shift.csv)
string(REGEX MATCH "one-sided 95 % upper \\| within 0.5 \\|" within_column "${output}")
string(REGEX MATCH "\\| 7 \\| wide/cp96 [^\n]*\\| (yes|no) \\| [0-9]+ \\|\n" seven "${output}")
if(NOT within_column OR NOT seven)
  message(FATAL_ERROR "within: no 'within 0.5' column of yes or no:\n${output}")
endif()
expect(2 penalty_without_shift --arms plain clip1.3 --by tx --max-penalty 0.5 ${DIR}/shift.csv)
expect(2 penalty_not_a_number --arms plain clip1.3 --by tx --shift --max-penalty x ${DIR}/shift.csv)
# Codex's case: 10 seeds, 6 and 10 dB. A loses all ten at 6 and 1-5 at 10 (on the grid at 10, by
# half); B loses 1-7 at 6 and 1-2 at 10 (crosses between). A draw with five or more of seeds 1-2
# and one or more of 3-5 puts B at 10 exactly and A above: A - B's minimum is 0 there. The lower
# bound of A - B (rank 250 of the minima) reaches 0 or below: an open draw is never dropped.
set(rows "")
foreach(seed RANGE 1 10)
  foreach(case "A;6;10" "A;10;5" "B;6;7" "B;10;2")
    list(GET case 0 arm)
    list(GET case 1 snr)
    list(GET case 2 lost)
    if(seed GREATER lost)
      set(ok 1)
    else()
      set(ok 0)
    endif()
    list(APPEND rows "r1,8,wide,awgn,none,7.3,8,0,0,design,truth,${arm},${snr},${seed},${ok},0")
  endforeach()
endforeach()
lines(censored ${rows})
expect(0 censored --arms A B --by tx --shift ${DIR}/censored.csv)
string(REGEX MATCH "\\| 8 \\| wide/cp96 [^\n]*\\| ([-+0-9.inf]+) to [-+0-9.inf]+ \\| [-+0-9.inf]+ \\| [0-9]+ \\|" row "${output}")
if(NOT row OR NOT CMAKE_MATCH_1 MATCHES "^(-|\\+0[.]00$)")
  message(FATAL_ERROR "censored: the lower bound must reach 0 or below (${CMAKE_MATCH_1}):\n${output}")
endif()
# One spelling per SNR: 0 and -0, 10 and 10.0, are one point: a frame given twice, named at its
# line. Both spellings in both arms (Codex on ede2b494): without the one spelling each would find
# its partner and the file would pass, so only the duplicate check can refuse it.
foreach(pair "0;-0" "10;10.0")
  list(GET pair 0 first)
  list(GET pair 1 second)
  lines(spelled "r1,${tx_setting},residual,plain,${first},1,1,0"
        "r1,${tx_setting},residual,plain,${second},1,1,0"
        "r1,${tx_setting},residual,clip1.3,${first},1,1,0"
        "r1,${tx_setting},residual,clip1.3,${second},1,1,0")
  expect(1 "spelled ${first} ${second}" --arms plain clip1.3 --by tx ${DIR}/spelled.csv)
  string(FIND "${errors}" "spelled.csv:3: frame" at)
  string(FIND "${errors}" "given twice for plain" twice)
  if(at EQUAL -1 OR twice EQUAL -1)
    message(FATAL_ERROR "spelled ${first} ${second}: not refused as a frame given twice: ${errors}")
  endif()
endforeach()
# One point across the arms, whatever each spells it; 10 and 10.25 are two.
lines(spelled "r1,${tx_setting},residual,plain,10,1,1,0" "r1,${tx_setting},residual,clip1.3,10.0,1,1,0")
expect(0 across_arms --arms plain clip1.3 --by tx ${DIR}/spelled.csv)
lines(spelled "r1,${tx_setting},residual,plain,10,1,1,0" "r1,${tx_setting},residual,plain,10.25,1,1,0"
      "r1,${tx_setting},residual,clip1.3,10,1,1,0" "r1,${tx_setting},residual,clip1.3,10.25,1,1,0")
expect(0 two_snrs --arms plain clip1.3 --by tx ${DIR}/spelled.csv)
# One seed has no spread to resample, and its clamped FERs are 0.5 at both ends (Codex on
# ede2b494): its shift and interval are unavailable, its counts still printed.
lines(one_seed "r1,${tx_setting},residual,plain,6,1,0,0" "r1,${tx_setting},residual,plain,10,1,1,0"
      "r1,${tx_setting},residual,plain,11,1,1,0" "r1,${tx_setting},residual,clip1.3,6,1,0,0"
      "r1,${tx_setting},residual,clip1.3,10,1,0,0" "r1,${tx_setting},residual,clip1.3,11,1,1,0")
expect(0 one_seed --arms plain clip1.3 --by tx --shift ${DIR}/one_seed.csv)
expect_prefixes(one_seed "| 5 | wide/cp96 | awgn | none | 7.3 | 8 | 0 | 0 | design | residual | one seed: none | ")
# Its pooled row too (Codex on 79a7413d): one plain-only win in three frames, no seed-block interval.
string(FIND "${output}" "| 3 | 1 | 1 | 0 | +33.33 pp | " pooled)
string(FIND "${output}" " | one seed: none |\n" blocked)
if(pooled EQUAL -1 OR blocked EQUAL -1)
  message(FATAL_ERROR "one_seed: the pooled row still shows a seed-block interval:\n${output}")
endif()

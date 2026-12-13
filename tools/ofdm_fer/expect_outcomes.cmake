# ofdm_fer --outcomes: one CSV line a frame after the header, as many decoded as the row says,
# and a second run appending without a second header.
#   cmake -DTOOL=<ofdm_fer> -DFILE=<path> -P this
file(REMOVE ${FILE})
foreach(run 1 2)
  execute_process(COMMAND ${TOOL} --rung 5 --snr-db 30 --frames 3 --noise residual --outcomes
                          ${FILE} RESULT_VARIABLE code OUTPUT_VARIABLE out ERROR_VARIABLE err
                  TIMEOUT 60)
  if(NOT code EQUAL 0)
    message(FATAL_ERROR "run ${run}: exit ${code}\n${out}${err}")
  endif()
endforeach()
file(STRINGS ${FILE} lines)
list(LENGTH lines n)
if(NOT n EQUAL 7)
  message(FATAL_ERROR "${n} lines, expected a header and 6 frames:\n${lines}")
endif()
list(GET lines 0 header)
if(NOT header STREQUAL "rung,geometry,channel,if_filter,noise,snr_db,seed,decoded,residual_read")
  message(FATAL_ERROR "header '${header}'")
endif()
list(GET lines 1 first)
if(NOT first STREQUAL "5,wide,good,none,residual,30,1,1,1")
  message(FATAL_ERROR "first frame '${first}'")
endif()
if(NOT out MATCHES "\\| 3/3 \\|")
  message(FATAL_ERROR "the row does not say 3/3:\n${out}")
endif()

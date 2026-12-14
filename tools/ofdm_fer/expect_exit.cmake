# One ofdm_fer command line, its exit code and its output checked together (a CTest regex alone
# passes whatever the exit code):
#   cmake -DTOOL=<ofdm_fer> -DARGS=<args, |-separated> -DEXIT=<code> -DPATTERN=<regex>
#         [-DSECONDS=<limit, 60 by default>] -P this
string(REPLACE "|" ";" args "${ARGS}")
if(NOT DEFINED SECONDS)
  set(SECONDS 60)
endif()
execute_process(COMMAND ${TOOL} ${args} RESULT_VARIABLE code OUTPUT_VARIABLE out
                ERROR_VARIABLE err TIMEOUT ${SECONDS})
if(NOT code STREQUAL EXIT)
  message(FATAL_ERROR "exit ${code}, expected ${EXIT}:\n${out}${err}")
endif()
if(NOT "${out}${err}" MATCHES "${PATTERN}")
  message(FATAL_ERROR "output does not match '${PATTERN}':\n${out}${err}")
endif()

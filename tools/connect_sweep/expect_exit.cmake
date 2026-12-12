# Runs COMMAND (a ;-list) and fails unless it exits with EXPECT: a CTest that a refusal or a
# missed requirement ends with its own status, not just any failure.
execute_process(COMMAND ${COMMAND} RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL EXPECT)
  message(FATAL_ERROR "exit status ${status}, expected ${EXPECT}")
endif()

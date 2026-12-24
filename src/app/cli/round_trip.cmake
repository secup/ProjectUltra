# Exercise the executable with a fresh output in this test's build directory.
string(RANDOM LENGTH 16 run)
set(wav "${CMAKE_CURRENT_BINARY_DIR}/ident ${run}.wav")
execute_process(COMMAND "${CLI}" encode ident wide "${wav}" ve2abc-10 K1ABC
                RESULT_VARIABLE written ERROR_VARIABLE error)
if(NOT written STREQUAL "0")
  message(FATAL_ERROR "Ident encode failed. ${error}")
endif()

execute_process(COMMAND "${CLI}" encode ident narrow "${wav}" K1ABC
                RESULT_VARIABLE overwrite ERROR_VARIABLE refused)
execute_process(COMMAND "${CLI}" decode "${wav}" 0x
                RESULT_VARIABLE invalid ERROR_VARIABLE reason)
execute_process(COMMAND "${CLI}" decode "${wav}" 0
                RESULT_VARIABLE read OUTPUT_VARIABLE frames ERROR_VARIABLE scope)
execute_process(COMMAND "${CLI}" decode "${wav}" --call W1AW K1ABC
                RESULT_VARIABLE named OUTPUT_VARIABLE public ERROR_VARIABLE limits)
execute_process(COMMAND "${CLI}" decode "${wav}" 0 --call VE2ABC-10 K1ABC
                RESULT_VARIABLE selected OUTPUT_VARIABLE with_channel)
execute_process(COMMAND "${CLI}" decode "${wav}" --call W1AW w1aw
                RESULT_VARIABLE same ERROR_VARIABLE names)
execute_process(COMMAND "${CLI}" decode "${wav}" --call W1AW
                RESULT_VARIABLE missing ERROR_VARIABLE usage)
file(REMOVE "${wav}")
if(NOT overwrite STREQUAL "1" OR NOT refused MATCHES "new WAV file")
  message(FATAL_ERROR "Expected refusal to overwrite an existing recording")
endif()
if(NOT invalid STREQUAL "1" OR NOT reason MATCHES "channel")
  message(FATAL_ERROR "Expected refusal of a malformed channel")
endif()
if(NOT read STREQUAL "0" OR NOT frames MATCHES "wide .*Ident VE2ABC-10 TO K1ABC")
  message(FATAL_ERROR "Unexpected decode output. ${frames} ${scope}")
endif()
if(NOT scope MATCHES "DATA and ACKs remain unread")
  message(FATAL_ERROR "The operator needs to know what the reader can decode")
endif()
if(NOT named STREQUAL "0" OR NOT selected STREQUAL "0" OR NOT public STREQUAL frames
   OR NOT with_channel STREQUAL frames OR NOT limits MATCHES "full-chirp controls")
  message(FATAL_ERROR "Public Ident missing with a call filter or channel")
endif()
if(NOT same STREQUAL "1" OR NOT names MATCHES "caller and callee"
   OR NOT missing STREQUAL "2" OR NOT usage MATCHES "--call CALLER CALLEE")
  message(FATAL_ERROR "Expected rejection of a repeated or missing station")
endif()

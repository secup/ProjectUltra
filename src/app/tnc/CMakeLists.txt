# The station as a host program's TNC (docs/design/app.md, The TNC): what a host says and hears, with no
# socket, and the server and program around it.

if(NOT TARGET ultra_app)
  return()
endif()

add_library(ultra_host STATIC changes.cpp command.cpp kept_files.cpp line_reader.cpp
                              monitor_lines.cpp outgoing.cpp
                              server.cpp session.cpp session_commands.cpp telemetry.cpp)
target_link_libraries(ultra_host PUBLIC ultra_app)
if(WIN32)
  target_link_libraries(ultra_host PRIVATE ws2_32)
endif()
ultra_apply_standards(ultra_host)

add_executable(ultra_tnc main.cpp stop_signals.cpp)
target_link_libraries(ultra_tnc PRIVATE ultra_host)
ultra_apply_standards(ultra_tnc)
ultra_operator_program(ultra_tnc)

add_executable(ultra-cli main.cpp)
target_link_libraries(ultra-cli PRIVATE ultra_engine)
ultra_apply_standards(ultra-cli)

add_test(NAME cli_recording COMMAND ${CMAKE_COMMAND} "-DCLI=$<TARGET_FILE:ultra-cli>"
         -P "${CMAKE_CURRENT_SOURCE_DIR}/round_trip.cmake")

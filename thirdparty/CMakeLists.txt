# Third-party code under its own licence, compiled without our warning flags: SYSTEM includes
# keep its headers' warnings out of -Werror builds.
add_library(ultra_pocketfft INTERFACE)
target_include_directories(ultra_pocketfft SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/pocketfft)

# The one portable audio library (SPEC, standard 17): miniaudio, its device I/O only.
add_library(ultra_miniaudio STATIC ${CMAKE_CURRENT_SOURCE_DIR}/miniaudio/miniaudio.cpp)
target_include_directories(ultra_miniaudio SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/miniaudio)
find_package(Threads REQUIRED)
target_link_libraries(ultra_miniaudio PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
if(UNIX AND NOT APPLE)
  target_link_libraries(ultra_miniaudio PUBLIC m)
endif()

# Third-party code under its own licence, compiled without our warning flags: SYSTEM includes
# keep its headers' warnings out of -Werror builds.
add_library(ultra_pocketfft INTERFACE)
target_include_directories(ultra_pocketfft SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/pocketfft)

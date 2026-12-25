cmake_minimum_required(VERSION 3.20)
project(ultra LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(cmake/Standards.cmake)
include(cmake/Modules.cmake)
include(cmake/Programs.cmake)
include(cmake/Version.cmake)

enable_testing()
add_subdirectory(thirdparty)
ultra_add_modules()
if(TARGET ultra_app)
  ultra_give_version(ultra_app)
  add_subdirectory(src/app/gui)
  add_subdirectory(src/app/tnc)
endif()
if(WIN32)
  target_link_libraries(ultra_audio PRIVATE ws2_32)  # tcp_client.cpp
endif()
add_subdirectory(tests)
add_subdirectory(tools)

# Offline comparison only. Normal builds need no v1 checkout or v1 dependencies.
if(ULTRA_V1_SOURCE_DIR)
  add_subdirectory(docs/study/parity/headless)
endif()

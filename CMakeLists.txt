cmake_minimum_required(VERSION 3.20)
project(ultra LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(cmake/Standards.cmake)
include(cmake/Modules.cmake)

enable_testing()
add_subdirectory(thirdparty)
ultra_add_modules()
add_subdirectory(src/app/gui)
add_subdirectory(tests)
add_subdirectory(tools)

# Offline comparison only. Normal builds need no v1 checkout or v1 dependencies.
if(ULTRA_V1_SOURCE_DIR)
  add_subdirectory(docs/study/parity/headless)
endif()

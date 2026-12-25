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

# Raw DEFLATE for link items. Keep the upstream filenames and the project's C++ toolchain.
set(miniz_sources miniz/miniz.c miniz/miniz_tdef.c miniz/miniz_tinfl.c)
set_source_files_properties(${miniz_sources} PROPERTIES LANGUAGE CXX)
add_library(ultra_miniz STATIC ${miniz_sources})
include(GenerateExportHeader)
generate_export_header(ultra_miniz BASE_NAME miniz)
target_include_directories(ultra_miniz SYSTEM PUBLIC
                           ${CMAKE_CURRENT_SOURCE_DIR}/miniz ${CMAKE_CURRENT_BINARY_DIR})
target_compile_definitions(ultra_miniz PUBLIC
                           MINIZ_NO_ARCHIVE_APIS MINIZ_NO_ARCHIVE_WRITING_APIS
                           MINIZ_NO_STDIO MINIZ_NO_TIME
                           MINIZ_NO_ZLIB_APIS MINIZ_NO_ZLIB_COMPATIBLE_NAMES)

# The window (src/app/gui) alone: SDL2 from the system, static or shared as it was built, and Dear
# ImGui drawing through it. Everything else builds without SDL2.
find_package(SDL2 CONFIG QUIET)
if(TARGET SDL2::SDL2)
  set(sdl2 SDL2::SDL2)
elseif(TARGET SDL2::SDL2-static)
  set(sdl2 SDL2::SDL2-static)
endif()
if(sdl2)
  add_library(ultra_imgui STATIC
              imgui/imgui.cpp imgui/imgui_draw.cpp imgui/imgui_tables.cpp imgui/imgui_widgets.cpp
              imgui/backends/imgui_impl_sdl2.cpp imgui/backends/imgui_impl_sdlrenderer2.cpp
              imgui/misc/cpp/imgui_stdlib.cpp)
  target_include_directories(ultra_imgui SYSTEM PUBLIC
                             ${CMAKE_CURRENT_SOURCE_DIR}/imgui ${CMAKE_CURRENT_SOURCE_DIR}/imgui/backends
                             ${CMAKE_CURRENT_SOURCE_DIR}/imgui/misc/cpp)
  target_compile_definitions(ultra_imgui PUBLIC IMGUI_DISABLE_OBSOLETE_FUNCTIONS)
  target_link_libraries(ultra_imgui PUBLIC ${sdl2})
endif()

include(hamlib.cmake)

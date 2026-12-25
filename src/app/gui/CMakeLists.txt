# The window over the shared app layer (docs/design/app.md, The window).

if(NOT TARGET ultra_app)
  return()
endif()

# What it does, without one: always built, so it is tested wherever app is.
add_library(ultra_desk STATIC colour_map.cpp constellation_image.cpp desk.cpp frame.cpp settings_faults.cpp
                              waterfall_image.cpp)
target_link_libraries(ultra_desk PUBLIC ultra_app)
ultra_apply_standards(ultra_desk)

if(NOT TARGET ultra_imgui)
  message(STATUS "SDL2 not found: the window, ultra_gui, is not built")
  return()
endif()

add_library(ultra_window STATIC alerts_panel.cpp callers_panel.cpp checks.cpp choices.cpp
                                 constellation_panel.cpp dial_panel.cpp first_start.cpp form.cpp
                                 heard_panel.cpp log_panel.cpp monitor_header.cpp monitor_panel.cpp
                                 question.cpp radio_chooser.cpp radio_page.cpp save_field.cpp
                                 settings_panel.cpp style.cpp texture.cpp title.cpp transfer_panel.cpp
                                 view.cpp waterfall_panel.cpp window.cpp)
target_link_libraries(ultra_window PUBLIC ultra_desk ultra_imgui)
ultra_apply_standards(ultra_window)

add_executable(ultra_gui main.cpp)
target_link_libraries(ultra_gui PRIVATE ultra_window)
ultra_apply_standards(ultra_gui)
ultra_operator_program(ultra_gui)
if(MSVC)  # a window, with no console behind it, entered at main all the same
  target_link_options(ultra_gui PRIVATE /SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup)
endif()
ultra_ship_hamlib(ultra_gui)
add_test(NAME ultra_gui_self_test COMMAND ultra_gui --self-test)
# The check of the window on the screen, where there is none.
add_test(NAME ultra_gui_check_window COMMAND ultra_gui --check-window)
set_tests_properties(ultra_gui_check_window PROPERTIES ENVIRONMENT SDL_VIDEODRIVER=dummy)
if(ULTRA_TSAN)
  set_property(
    TEST ultra_gui_self_test ultra_gui_check_window
    APPEND
    PROPERTY ENVIRONMENT
             "TSAN_OPTIONS=suppressions=${PROJECT_SOURCE_DIR}/tests/gui/system_locks.tsan")
endif()

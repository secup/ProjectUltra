# Compiler standards every target follows (docs/SPEC.md, standard 16): all warnings are errors on
# clang, gcc and MSVC; sanitizer builds are options CI turns on.

option(ULTRA_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ULTRA_TSAN "Build with ThreadSanitizer" OFF)
# The long air-session tests at a sanitizer's length (tests/check.hpp, kSanitizerSized): on with
# either sanitizer; on its own, it runs those lengths without one, to measure or debug them.
option(ULTRA_SANITIZER_SIZED "Run the long tests at their sanitizer length" OFF)

function(ultra_apply_standards target)
  get_target_property(kind ${target} TYPE)
  if(kind STREQUAL "INTERFACE_LIBRARY")
    return()
  endif()
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /WX /permissive- /utf-8)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion
                                             -Werror)
  endif()
  if(ULTRA_SANITIZE AND NOT MSVC)
    target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer
                                             -fno-sanitize-recover=all)
    target_link_options(${target} PRIVATE -fsanitize=address,undefined)
  endif()
  if(ULTRA_TSAN AND NOT MSVC)
    target_compile_options(${target} PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(${target} PRIVATE -fsanitize=thread)
  endif()
endfunction()

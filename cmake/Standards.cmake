# Compiler standards every target follows (docs/SPEC.md, standard 16): all warnings are errors on
# clang, gcc and MSVC; sanitizer builds are options CI turns on.

option(ULTRA_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ULTRA_TSAN "Build with ThreadSanitizer" OFF)
# The long air-session tests at a sanitizer's length (tests/check.hpp, kSanitizerSized): on with
# either sanitizer; on its own, it runs those lengths without one, to measure or debug them.
option(ULTRA_SANITIZER_SIZED "Run the long tests at their sanitizer length" OFF)
# The sanitizer options instrument through the gcc/clang flags. MSVC has no UndefinedBehaviorSanitizer
# or ThreadSanitizer, so an MSVC build that asked for one would be sized for a sanitizer and carry
# none. An MSVC address-sanitizer build adds /fsanitize=address itself, through CXXFLAGS (which
# keeps MSVC's default flags; setting CMAKE_CXX_FLAGS replaces them), from a developer prompt (the
# ASan libraries on LIB; Visual Studio's C++ AddressSanitizer component installed), with
# ULTRA_SANITIZER_SIZED.
if(MSVC AND (ULTRA_SANITIZE OR ULTRA_TSAN))
  message(FATAL_ERROR "ULTRA_SANITIZE and ULTRA_TSAN need gcc or clang. For AddressSanitizer on "
                      "MSVC, install Visual Studio's C++ AddressSanitizer component and configure "
                      "a fresh build tree from a developer prompt with the environment "
                      "CXXFLAGS=/fsanitize=address and -DULTRA_SANITIZER_SIZED=ON")
endif()

# A designated initializer names every field that has no default (clang 19 and later): a field
# left out is silently zero, as an ACK window's code once was in a test (an invalid code, caught
# only by an assert). gcc and older clang do not know the warning; the Mac builds carry it.
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag(-Wmissing-designated-field-initializers ULTRA_HAS_DESIGNATED_FIELD_CHECK)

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
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 13)
      # gcc 12 takes "text" + std::string for overlapping memory (its bug 105651): only a warning.
      target_compile_options(${target} PRIVATE -Wno-error=restrict)
    endif()
    if(ULTRA_HAS_DESIGNATED_FIELD_CHECK)
      target_compile_options(${target} PRIVATE -Wmissing-designated-field-initializers)
    endif()
  endif()
  if(WIN32)  # windows.h without its min and max macros and the interfaces nothing here uses
    target_compile_definitions(${target} PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
  endif()
  if(ULTRA_SANITIZE)
    target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer
                                             -fno-sanitize-recover=all)
    target_link_options(${target} PRIVATE -fsanitize=address,undefined)
  endif()
  if(ULTRA_TSAN)
    target_compile_options(${target} PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(${target} PRIVATE -fsanitize=thread)
  endif()
endfunction()

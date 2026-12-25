# The version of what is built: `git describe` of the tree at every build, not at configure time.
# app/version.hpp gives it to the programs, and a package takes it from them (packaging/).
#
# Included, it adds the target that writes it; as a script (cmake -P) it is that target's command.

if(CMAKE_SCRIPT_MODE_FILE)
  execute_process(COMMAND git -C ${ROOT} describe --tags --always --dirty
                  OUTPUT_VARIABLE ULTRA_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE
                  ERROR_QUIET RESULT_VARIABLE failed)
  if(failed)
    set(ULTRA_VERSION "unknown")  # sources without their history
  endif()
  configure_file(${CMAKE_CURRENT_LIST_DIR}/version.cpp.in ${OUT} @ONLY)  # written if it changed
  return()
endif()

function(ultra_give_version target)
  set(out ${CMAKE_BINARY_DIR}/generated/version.cpp)
  add_custom_target(ultra_version
                    COMMAND ${CMAKE_COMMAND} -DROOT=${CMAKE_SOURCE_DIR} -DOUT=${out}
                            -P ${CMAKE_SOURCE_DIR}/cmake/Version.cmake
                    BYPRODUCTS ${out} VERBATIM)
  target_sources(${target} PRIVATE ${out})
  add_dependencies(${target} ultra_version)
endfunction()

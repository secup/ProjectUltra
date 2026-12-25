# One library target per module, linked to exactly the modules cmake/modules.txt allows it.
# Headers are included by module path ("rx/pipeline.hpp"), so src/ is the include root.

set(ULTRA_MODULES_FILE ${CMAKE_SOURCE_DIR}/cmake/modules.txt)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ULTRA_MODULES_FILE})

# Reads the layering table into ULTRA_MODULE_ORDER and ULTRA_DEPS_<module>.
function(ultra_read_module_table)
  file(STRINGS ${ULTRA_MODULES_FILE} lines REGEX "^[a-z]+:")
  set(order "")
  foreach(line IN LISTS lines)
    string(REGEX MATCH "^([a-z]+):(.*)$" _ ${line})
    set(name ${CMAKE_MATCH_1})
    string(STRIP "${CMAKE_MATCH_2}" deps)
    separate_arguments(deps)
    list(APPEND order ${name})
    set(ULTRA_DEPS_${name} "${deps}" PARENT_SCOPE)
  endforeach()
  set(ULTRA_MODULE_ORDER "${order}" PARENT_SCOPE)
endfunction()

# A module with .cpp files is a static library; one with headers only is an interface library.
function(ultra_module name)
  set(dir ${CMAKE_SOURCE_DIR}/src/${name})
  file(GLOB sources CONFIGURE_DEPENDS ${dir}/*.cpp)
  if(sources)
    add_library(ultra_${name} STATIC ${sources})
    target_include_directories(ultra_${name} PUBLIC ${CMAKE_SOURCE_DIR}/src)
    set(scope PUBLIC)
  else()
    add_library(ultra_${name} INTERFACE)
    target_include_directories(ultra_${name} INTERFACE ${CMAKE_SOURCE_DIR}/src)
    set(scope INTERFACE)
  endif()
  # Modules a module depends on are part of its interface; third-party code stays private to it.
  foreach(dep IN LISTS ULTRA_DEPS_${name})
    if(NOT TARGET ultra_${dep})
      continue()
    endif()
    if(dep IN_LIST ULTRA_MODULE_ORDER OR scope STREQUAL "INTERFACE")
      target_link_libraries(ultra_${name} ${scope} ultra_${dep})
    else()
      target_link_libraries(ultra_${name} PRIVATE ultra_${dep})
    endif()
  endforeach()
  ultra_apply_standards(ultra_${name})
endfunction()

# What a module that holds code needs and this build has not: a third-party library that is not on
# this computer, or a module left out for that reason. Empty when it can be built.
function(ultra_missing_for name result)
  set(missing "")
  foreach(dep IN LISTS ULTRA_DEPS_${name})
    if(TARGET ultra_${dep})
      continue()
    endif()
    if(NOT dep IN_LIST ULTRA_MODULE_ORDER OR IS_DIRECTORY ${CMAKE_SOURCE_DIR}/src/${dep})
      list(APPEND missing ${dep})
    endif()
  endforeach()
  set(${result} "${missing}" PARENT_SCOPE)
endfunction()

macro(ultra_add_modules)
  ultra_read_module_table()
  foreach(module IN LISTS ULTRA_MODULE_ORDER)
    if(IS_DIRECTORY ${CMAKE_SOURCE_DIR}/src/${module})
      ultra_missing_for(${module} missing)
      if(missing)
        message(STATUS "Module ${module} is left out: no ${missing}")
      else()
        ultra_module(${module})
      endif()
    endif()
  endforeach()
endmacro()

# Puts what Hamlib needs at run time beside a program that links module rig (Windows; elsewhere
# the system has it).
function(ultra_ship_hamlib program)
  if(ULTRA_HAMLIB_FILES)
    add_custom_command(TARGET ${program} POST_BUILD
                       COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ULTRA_HAMLIB_FILES}
                               $<TARGET_FILE_DIR:${program}>
                       VERBATIM)
  endif()
endfunction()

# Hamlib, the radio library (SPEC, standard 17): module rig alone uses it. Windows takes the
# project's own prebuilt package kept here; elsewhere it is the system's. Without it there is no
# ultra_hamlib target, and rig and what needs rig are left out of the build.

# The files a Windows program needs beside it: Hamlib's DLL, the three it loads, and its licence.
# Empty where Hamlib is the system's.
set(ULTRA_HAMLIB_FILES "" CACHE INTERNAL "")

if(NOT WIN32)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(HAMLIB QUIET IMPORTED_TARGET hamlib)
  endif()
  if(HAMLIB_FOUND)
    add_library(ultra_hamlib INTERFACE)
    target_link_libraries(ultra_hamlib INTERFACE PkgConfig::HAMLIB)
    message(STATUS "Hamlib ${HAMLIB_VERSION}")
  endif()
  return()
endif()

set(name hamlib-w64-4.7.1)
set(package ${CMAKE_CURRENT_BINARY_DIR}/hamlib/${name})
if(NOT EXISTS ${package}/bin/libhamlib-4.dll)
  file(ARCHIVE_EXTRACT INPUT ${CMAKE_CURRENT_SOURCE_DIR}/hamlib-windows/${name}.zip
       DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/hamlib)
endif()

add_library(ultra_hamlib INTERFACE)
if(MSVC)
  # The package lists the DLL's exports; MSVC's librarian makes the import library from them.
  set(import_library ${CMAKE_CURRENT_BINARY_DIR}/hamlib/libhamlib-4.lib)
  if(NOT EXISTS ${import_library})
    execute_process(COMMAND ${CMAKE_AR} /nologo /machine:x64 /def:${package}/lib/msvc/libhamlib-4.def
                            /out:${import_library}
                    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/hamlib
                    OUTPUT_VARIABLE said ERROR_VARIABLE said RESULT_VARIABLE failed)
    if(failed)
      message(FATAL_ERROR "No import library for Hamlib: ${said}")
    endif()
  endif()
  target_include_directories(ultra_hamlib SYSTEM INTERFACE
                             ${CMAKE_CURRENT_SOURCE_DIR}/hamlib-windows/pthread_shim)
else()
  set(import_library ${package}/lib/gcc/libhamlib.dll.a)
endif()
target_include_directories(ultra_hamlib SYSTEM INTERFACE ${package}/include)
target_link_libraries(ultra_hamlib INTERFACE ${import_library})

# The licence under the library's name: every package calls its own COPYING.
configure_file(${package}/COPYING.LIB.txt ${CMAKE_CURRENT_BINARY_DIR}/hamlib/hamlib-LICENSE.txt
               COPYONLY)
set(dlls libhamlib-4.dll libusb-1.0.dll libgcc_s_seh-1.dll libwinpthread-1.dll)
list(TRANSFORM dlls PREPEND ${package}/bin/)
set(ULTRA_HAMLIB_FILES ${dlls} ${CMAKE_CURRENT_BINARY_DIR}/hamlib/hamlib-LICENSE.txt
    CACHE INTERNAL "")

# The programs an operator runs: target `programs` builds them, and an install puts them and what
# they need of Hamlib in one folder, from which packaging/package.py makes the package.

add_custom_target(programs)

function(ultra_operator_program program)
  add_dependencies(programs ${program})
  ultra_ship_hamlib(${program})
  install(TARGETS ${program} RUNTIME DESTINATION .)
  if(ULTRA_HAMLIB_FILES)
    install(FILES ${ULTRA_HAMLIB_FILES} DESTINATION .)
  endif()
endfunction()

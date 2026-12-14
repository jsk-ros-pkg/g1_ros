function(inspire_dfq_urdf source destination sides)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(script "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/scale_dfq_hand_mass.py")
  get_filename_component(folder "${destination}" DIRECTORY)
  set(output "${CMAKE_CURRENT_BINARY_DIR}/${destination}")
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${folder}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}" "${script}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${script}" "${source}" "${output}" "${sides}"
    COMMAND_ERROR_IS_FATAL ANY
  )
  install(FILES "${output}" DESTINATION "share/${PROJECT_NAME}/${folder}")
endfunction()

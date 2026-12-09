# Provide an imported target for the lely libraries, so downstream packages can use
# target_link_libraries(<tgt> PUBLIC ${lely_core_libraries_TARGETS}) instead of the
# removed ament_target_dependencies(). lely is built with autotools and has no CMake
# export of its own, so the target is assembled from the installed files here.
if(NOT TARGET lely_core_libraries::lely_core_libraries)
  get_filename_component(_lely_prefix "${lely_core_libraries_DIR}/../../.." ABSOLUTE)
  set(_lely_libs)
  foreach(_lely_lib lely-can lely-co lely-coapp lely-ev lely-io2 lely-io lely-libc lely-tap lely-util)
    find_library(_lely_lib_path_${_lely_lib} NAMES ${_lely_lib}
      PATHS "${_lely_prefix}/lib" NO_DEFAULT_PATH NO_CACHE)
    if(NOT _lely_lib_path_${_lely_lib})
      message(FATAL_ERROR "lely_core_libraries: library '${_lely_lib}' not found in '${_lely_prefix}/lib'")
    endif()
    list(APPEND _lely_libs "${_lely_lib_path_${_lely_lib}}")
    unset(_lely_lib_path_${_lely_lib})
  endforeach()
  add_library(lely_core_libraries::lely_core_libraries INTERFACE IMPORTED)
  set_target_properties(lely_core_libraries::lely_core_libraries PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${_lely_prefix}/include"
    INTERFACE_LINK_LIBRARIES "${_lely_libs}"
  )
  unset(_lely_prefix)
  unset(_lely_libs)
  unset(_lely_lib)
endif()
set(lely_core_libraries_TARGETS lely_core_libraries::lely_core_libraries)

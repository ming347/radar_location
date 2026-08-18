# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_radar_loc_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED radar_loc_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(radar_loc_FOUND FALSE)
  elseif(NOT radar_loc_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(radar_loc_FOUND FALSE)
  endif()
  return()
endif()
set(_radar_loc_CONFIG_INCLUDED TRUE)

# output package information
if(NOT radar_loc_FIND_QUIETLY)
  message(STATUS "Found radar_loc: 0.1.0 (${radar_loc_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'radar_loc' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${radar_loc_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(radar_loc_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${radar_loc_DIR}/${_extra}")
endforeach()

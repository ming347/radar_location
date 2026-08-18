# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_pavo2_ros_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED pavo2_ros_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(pavo2_ros_FOUND FALSE)
  elseif(NOT pavo2_ros_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(pavo2_ros_FOUND FALSE)
  endif()
  return()
endif()
set(_pavo2_ros_CONFIG_INCLUDED TRUE)

# output package information
if(NOT pavo2_ros_FIND_QUIETLY)
  message(STATUS "Found pavo2_ros: 1.5.2 (${pavo2_ros_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'pavo2_ros' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${pavo2_ros_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(pavo2_ros_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${pavo2_ros_DIR}/${_extra}")
endforeach()

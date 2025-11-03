# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_autopilot_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED autopilot_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(autopilot_FOUND FALSE)
  elseif(NOT autopilot_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(autopilot_FOUND FALSE)
  endif()
  return()
endif()
set(_autopilot_CONFIG_INCLUDED TRUE)

# output package information
if(NOT autopilot_FIND_QUIETLY)
  message(STATUS "Found autopilot: 0.0.0 (${autopilot_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'autopilot' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${autopilot_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(autopilot_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${autopilot_DIR}/${_extra}")
endforeach()

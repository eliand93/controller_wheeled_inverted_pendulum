# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_segway_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED segway_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(segway_FOUND FALSE)
  elseif(NOT segway_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(segway_FOUND FALSE)
  endif()
  return()
endif()
set(_segway_CONFIG_INCLUDED TRUE)

# output package information
if(NOT segway_FIND_QUIETLY)
  message(STATUS "Found segway: 0.0.1 (${segway_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'segway' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${segway_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(segway_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${segway_DIR}/${_extra}")
endforeach()

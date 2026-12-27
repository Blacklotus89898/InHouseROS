# Installs a library so that other projects can use it as ihrs::<name>.
#
#   ihrs_install_library(<name> [EXCLUDE <pattern>...])
#       target ihrs_<name>, headers in include/ except those matching a pattern
#
# Does nothing when IHRS_INSTALL is off. The package files are added at the end
# by ihrs_install_package().

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

function(ihrs_install_library name)
  if(NOT IHRS_INSTALL)
    return()
  endif()
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "EXCLUDE")
  set(excludes)
  foreach(pattern IN LISTS arg_EXCLUDE)
    list(APPEND excludes PATTERN "${pattern}" EXCLUDE)
  endforeach()
  set_target_properties(ihrs_${name} PROPERTIES EXPORT_NAME ${name})
  install(TARGETS ihrs_${name} EXPORT InHouseROSTargets
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(DIRECTORY include/ihrs DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    PATTERN "webrtc_*" EXCLUDE # ihrs::transport_webrtc is not installed
    ${excludes})
endfunction()

function(ihrs_install_package)
  if(NOT IHRS_INSTALL)
    return()
  endif()
  set(destination ${CMAKE_INSTALL_LIBDIR}/cmake/InHouseROS)
  install(EXPORT InHouseROSTargets NAMESPACE ihrs:: DESTINATION ${destination})
  configure_package_config_file(
    ${PROJECT_SOURCE_DIR}/cmake/InHouseROSConfig.cmake.in
    ${PROJECT_BINARY_DIR}/InHouseROSConfig.cmake
    INSTALL_DESTINATION ${destination})
  # Only a new major version may break the API (docs/adr/0031-what-1-0-keeps-stable.md).
  write_basic_package_version_file(${PROJECT_BINARY_DIR}/InHouseROSConfigVersion.cmake
    COMPATIBILITY SameMajorVersion)
  install(FILES
    ${PROJECT_BINARY_DIR}/InHouseROSConfig.cmake
    ${PROJECT_BINARY_DIR}/InHouseROSConfigVersion.cmake
    DESTINATION ${destination})
endfunction()

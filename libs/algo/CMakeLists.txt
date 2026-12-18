# ihrs::algo - robotics algorithms library
# (planning, control, localization, kinematics, perception, decision, viz)

add_subdirectory(src)

ihrs_install_library(algo EXCLUDE "simulators") # the SDL2 visualizer is not installed
if(IHRS_INSTALL)
  install(DIRECTORY third_party/Eigen/Eigen
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ihrs/third_party/eigen3)
  install(FILES third_party/Eigen/COPYING.MPL2 third_party/Eigen/COPYING.README
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ihrs/third_party/eigen3)
endif()

if(IHRS_BUILD_EXAMPLES AND TARGET ihrs_algo_viz) # every example opens an SDL2 window
  add_subdirectory(examples)
endif()

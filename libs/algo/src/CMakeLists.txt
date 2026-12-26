set(IHRS_ALGO_SOURCES
    common/math_utils.cpp
    control/pid.cpp
    control/pure_pursuit.cpp
    control/mpc.cpp
    decision/fsm/state_machine.cpp
    decision/mdp_solver.cpp
    kinematics/two_link_arm.cpp
    kinematics/arm_3d.cpp
    kinematics/reach_arm.cpp
    kinematics/n_link_arm.cpp
    kinematics/six_link_arm.cpp
    localization/kalman_filter_1d.cpp
    localization/particle_filter.cpp
    perception/occupancy_grid.cpp
    perception/voxel_grid.cpp
    perception/elevation_map.cpp
    perception/traversability.cpp
    perception/bumps.cpp
    planning/graph_search/astar.cpp
    planning/sampling_based/rrt.cpp
    planning/sampling_based/rrt_star.cpp
    planning/sampling_based/prm.cpp
    planning/space.cpp
)

add_library(ihrs_algo ${IHRS_ALGO_SOURCES})
add_library(ihrs::algo ALIAS ihrs_algo)

target_include_directories(ihrs_algo PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
)
# Eigen is part of the public API (ihrs/algo/common/types.hpp), so it is installed
# with ihrs::algo: users get the exact version it was built with.
target_include_directories(ihrs_algo SYSTEM PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../third_party/Eigen>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ihrs/third_party/eigen3>
)
target_compile_features(ihrs_algo PUBLIC cxx_std_20)
target_link_libraries(ihrs_algo PRIVATE $<BUILD_INTERFACE:ihrs_warnings_legacy>)
# The log of ihrs::core, without its strict warnings (see cmake/IhrsWarnings.cmake).
target_link_libraries(ihrs_algo PRIVATE ihrs::core)
set_target_properties(ihrs_algo PROPERTIES IHRS_RELAXED_WARNINGS ON)

# The SDL2 window for graphs: only for the examples, never installed.
find_package(SDL2 QUIET)
if(SDL2_FOUND)
    add_library(ihrs_algo_viz simulators/viz/graph_visualizer.cpp)
    target_link_libraries(ihrs_algo_viz PUBLIC ihrs_algo PRIVATE ihrs_warnings_legacy)
    if(TARGET SDL2::SDL2)
        target_link_libraries(ihrs_algo_viz PUBLIC SDL2::SDL2)
    else()
        target_link_libraries(ihrs_algo_viz PUBLIC ${SDL2_LIBRARIES})
        target_include_directories(ihrs_algo_viz PUBLIC ${SDL2_INCLUDE_DIRS})
    endif()
endif()

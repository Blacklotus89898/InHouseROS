# ihrs::algo - robotics algorithms library
# (planning, control, localization, kinematics, perception, decision, viz)

add_subdirectory(src)

if(IHRS_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

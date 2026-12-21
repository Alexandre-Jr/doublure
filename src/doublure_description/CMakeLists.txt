cmake_minimum_required(VERSION 3.8)
project(doublure_description)

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY config launch rviz urdf DESTINATION share/${PROJECT_NAME})

# The look of each car: config/<name>.yaml -> meshes/<name>/body.dae and rim.dae.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB car_files CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/config/*.yaml)
set(generator ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_body.py)
file(GLOB_RECURSE generator_files CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py)
set(stamps)
foreach(car_file ${car_files})
  get_filename_component(name ${car_file} NAME_WE)
  set(stamp ${CMAKE_CURRENT_BINARY_DIR}/${name}.stamp)
  add_custom_command(
    OUTPUT ${stamp}
    COMMAND ${Python3_EXECUTABLE} ${generator} ${car_file} ${CMAKE_CURRENT_BINARY_DIR}/meshes/${name}
    COMMAND ${CMAKE_COMMAND} -E touch ${stamp}
    DEPENDS ${car_file} ${generator_files}
    COMMENT "Generating the body of ${name}")
  list(APPEND stamps ${stamp})
endforeach()
# The opponents (doublure_traffic): the generic car, one paint per opponent, in
# this order. No red and no green: the robot looks for them on the walls
# (2024-25 code: hue 0-10 or 160-180, and 30-80, of 180); no pink nor yellow either.
set(opponent_paints
  "1_blue:0.10 0.30 0.90" "2_white:0.92 0.92 0.92" "3_purple:0.45 0.18 0.75"
  "4_black:0.08 0.08 0.09" "5_cyan:0.05 0.62 0.85" "6_orange:0.95 0.52 0.05"
  "7_grey:0.45 0.46 0.48")
foreach(paint ${opponent_paints})
  string(REPLACE ":" ";" parts ${paint})
  list(GET parts 0 name)
  list(GET parts 1 colour)
  separate_arguments(colour)
  set(stamp ${CMAKE_CURRENT_BINARY_DIR}/opponent_${name}.stamp)
  add_custom_command(
    OUTPUT ${stamp}
    COMMAND ${Python3_EXECUTABLE} ${generator} ${CMAKE_CURRENT_SOURCE_DIR}/config/generic.yaml
            ${CMAKE_CURRENT_BINARY_DIR}/meshes/opponents/${name} --paint ${colour}
    COMMAND ${CMAKE_COMMAND} -E touch ${stamp}
    DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/config/generic.yaml ${generator_files}
    COMMENT "Generating the body of opponent ${name}")
  list(APPEND stamps ${stamp})
endforeach()
add_custom_target(meshes ALL DEPENDS ${stamps})
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/meshes DESTINATION share/${PROJECT_NAME})

ament_package()

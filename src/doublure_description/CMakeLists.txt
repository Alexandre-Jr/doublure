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
add_custom_target(meshes ALL DEPENDS ${stamps})
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/meshes DESTINATION share/${PROJECT_NAME})

ament_package()

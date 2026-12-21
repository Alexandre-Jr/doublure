cmake_minimum_required(VERSION 3.8)
project(doublure_worlds)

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

# Generated worlds: one per track file, tracks/<name>.yaml -> worlds/<name>.sdf,
# with its floor picture worlds/<name>_floor.png and its walls worlds/<name>_walls.json.
# A track that breaks the rules or does not close stops the build.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB track_files CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tracks/*.yaml)
set(generator ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_track.py)
file(GLOB generator_files CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py)
set(generated_worlds)
foreach(track_file ${track_files})
  get_filename_component(name ${track_file} NAME_WE)
  set(world ${CMAKE_CURRENT_BINARY_DIR}/worlds/${name}.sdf)
  set(floor ${CMAKE_CURRENT_BINARY_DIR}/worlds/${name}_floor.png)
  set(walls ${CMAKE_CURRENT_BINARY_DIR}/worlds/${name}_walls.json)
  add_custom_command(
    OUTPUT ${world} ${floor} ${walls}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/worlds
    COMMAND ${Python3_EXECUTABLE} ${generator} ${track_file} --world ${world}
    DEPENDS ${track_file} ${generator_files}
    COMMENT "Generating world ${name} from tracks/${name}.yaml")
  list(APPEND generated_worlds ${world} ${floor} ${walls})
endforeach()
add_custom_target(generated_worlds ALL DEPENDS ${generated_worlds})
install(FILES ${generated_worlds} DESTINATION share/${PROJECT_NAME}/worlds)
# The track files too: sim.launch.py reads their start positions.
install(FILES ${track_files} DESTINATION share/${PROJECT_NAME}/tracks)

ament_package()

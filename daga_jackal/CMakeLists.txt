cmake_minimum_required(VERSION 3.0.2)
project(daga_jackal)

add_compile_options(-std=c++14 -Wall)

find_package(catkin REQUIRED COMPONENTS
  rospy
  roscpp
  nav_core
  costmap_2d
  pluginlib
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
)

catkin_python_setup()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES daga_jackal_path_planner
  CATKIN_DEPENDS roscpp nav_core costmap_2d pluginlib nav_msgs geometry_msgs std_msgs tf2
)

include_directories(include ${catkin_INCLUDE_DIRS})

# move_base "global planner" plugin that only hands the DAGA route to DWA (it plans nothing).
# Its own library and class name (daga_jackal/DagaPathPlanner): independent of the KITI package.
add_library(daga_jackal_path_planner src/daga_path_planner.cpp)
target_link_libraries(daga_jackal_path_planner ${catkin_LIBRARIES})
add_dependencies(daga_jackal_path_planner ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS
  # navigation stack (simulation and real Jackal)
  scripts/jackal_nav_supervisor.py
  scripts/collision_monitor.py
  scripts/jackal_base_bridge.py
  scripts/scan_prefilter.py
  scripts/pixhawk_stream_rate.py
  # read-only observers
  scripts/live_map.py
  scripts/mission_recorder.py
  # SIMULATION / TEST ONLY
  scripts/jackal_urdf.py
  scripts/sim_spawn_jackal.py
  scripts/sim_jackal_glue.py
  scripts/sim_spawn_obstacle.py
  scripts/sim_replay_route.py
  scripts/sim_fake_jackal.py
  # tools, run by hand
  scripts/build_world_from_daga_map.py
  scripts/coordinate_check.py
  scripts/check_env.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# a shell script: NOT in catkin_install_python (that would make a Python relay of it in devel)
install(PROGRAMS scripts/sim_start_sitl.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(TARGETS daga_jackal_path_planner
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(FILES daga_path_planner_plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY launch config urdf maps worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

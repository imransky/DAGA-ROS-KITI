cmake_minimum_required(VERSION 3.0.2)
project(daga_guided_follower)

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
  LIBRARIES daga_path_planner
  CATKIN_DEPENDS roscpp nav_core costmap_2d pluginlib nav_msgs geometry_msgs std_msgs tf2
)

include_directories(include ${catkin_INCLUDE_DIRS})

# move_base "global planner" plugin that only hands the DAGA route to DWA (it plans nothing)
add_library(daga_path_planner src/daga_path_planner.cpp)
target_link_libraries(daga_path_planner ${catkin_LIBRARIES})
add_dependencies(daga_path_planner ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS
  # v0.2 (Option A): move_base + dwa_local_planner, DAGA = only global planner
  scripts/guided_nav_supervisor.py
  scripts/collision_monitor.py
  scripts/mavros_bridge.py
  scripts/scan_prefilter.py
  scripts/pixhawk_stream_rate.py
  scripts/sim_fake_fcu.py
  # v0.1 (kept for reference, not used by the guided_nav launch files)
  scripts/guided_follower_node.py
  scripts/offline_follow_test.py
  # simulation helpers (both versions)
  scripts/sim_guided_starter.py
  scripts/sim_spawn_obstacle.py
  scripts/sim_replay_route.py
  # v0.3.3: the look of the real KITI in Gazebo and RViz (display only)
  scripts/sim_spawn_kiti_rover.py
  scripts/kiti_display_urdf.py
  scripts/kiti_model_check.py
  # v0.3.5: makes the logo plates of meshes/ (a tool, run by hand; display only)
  scripts/kiti_logo_make.py
  scripts/kiti_paint_make.py
  scripts/kiti_wheel_make.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(TARGETS daga_path_planner
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(FILES daga_path_planner_plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY launch config urdf meshes DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

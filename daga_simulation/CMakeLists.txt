cmake_minimum_required(VERSION 3.0.2)
project(daga_simulation)
find_package(catkin REQUIRED COMPONENTS rospy)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/build_world_from_daga_map.py
  scripts/spawn_rover.py
  scripts/spawn_blocking_obstacle.py
  scripts/mock_matlab_bridge.py
  scripts/sim_auto_starter.py
  scripts/validate_simulation.py
  scripts/record_validation.py
  scripts/check_sitl_mavros.py
  scripts/check_lidar_forward.py
  scripts/coordinate_check.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/start_sitl.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config models worlds maps rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

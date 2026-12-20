cmake_minimum_required(VERSION 3.20)
project(projecte_final)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)

install(DIRECTORY behavior_trees config launch maps urdf rviz world DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/scan_merger.py DESTINATION lib/${PROJECT_NAME} RENAME scan_merger)
install(PROGRAMS scripts/odometry.py DESTINATION lib/${PROJECT_NAME} RENAME odometry)
install(PROGRAMS scripts/waypoint_follower.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/waypoint_cmd.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/aruco_detector.py DESTINATION lib/${PROJECT_NAME} RENAME aruco_detector)
install(PROGRAMS scripts/aruco_localizer.py DESTINATION lib/${PROJECT_NAME} RENAME aruco_localizer)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ros_domain_id.dsv" "set;ROS_DOMAIN_ID;20\n")
ament_environment_hooks("${CMAKE_CURRENT_BINARY_DIR}/ros_domain_id.dsv")

ament_package()

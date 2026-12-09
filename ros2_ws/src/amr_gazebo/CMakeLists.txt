cmake_minimum_required(VERSION 3.8)
project(amr_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds rviz DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sim_cmd_guard scripts/wheel_odometry scripts/sim_sensors scripts/front_scan_filter DESTINATION lib/${PROJECT_NAME})
ament_package()

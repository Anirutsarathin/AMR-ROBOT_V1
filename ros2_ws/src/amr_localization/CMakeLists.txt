cmake_minimum_required(VERSION 3.8)
project(amr_localization)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/clock_epoch_guard DESTINATION lib/${PROJECT_NAME})
ament_package()

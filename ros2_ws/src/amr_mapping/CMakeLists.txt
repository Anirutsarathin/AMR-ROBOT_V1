cmake_minimum_required(VERSION 3.8)
project(amr_mapping)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch rviz maps DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/save_factory_map DESTINATION lib/${PROJECT_NAME})
ament_package()

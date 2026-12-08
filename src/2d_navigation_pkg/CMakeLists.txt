cmake_minimum_required(VERSION 3.8)
project(navigation_2d_pkg)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/record_path.py scripts/follow_path.py DESTINATION lib/${PROJECT_NAME})

ament_package()

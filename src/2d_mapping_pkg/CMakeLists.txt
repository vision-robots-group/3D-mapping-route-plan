cmake_minimum_required(VERSION 3.8)
project(mapping_2d_pkg)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mapping_bag.py DESTINATION lib/${PROJECT_NAME})

ament_package()

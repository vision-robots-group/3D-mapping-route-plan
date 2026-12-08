cmake_minimum_required(VERSION 3.8)
project(route_planning_pkg)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/nav_planning_routes.py scripts/plan_route.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/grid_planning.py DESTINATION lib/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.25)
project(recycling_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS scripts/recycle_goal.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

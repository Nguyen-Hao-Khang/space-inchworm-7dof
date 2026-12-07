cmake_minimum_required(VERSION 3.8)
project(inchworm_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/base_swap_fsm.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

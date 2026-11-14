cmake_minimum_required(VERSION 3.8)
project(jxb_gazebo)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/demo_motion.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

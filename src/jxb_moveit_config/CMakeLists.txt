cmake_minimum_required(VERSION 3.8)
project(jxb_moveit_config)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/plan_demo.py
  scripts/print_joint_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

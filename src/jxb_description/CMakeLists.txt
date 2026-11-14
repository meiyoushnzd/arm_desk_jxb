cmake_minimum_required(VERSION 3.8)
project(jxb_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz meshes config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/validate_model.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

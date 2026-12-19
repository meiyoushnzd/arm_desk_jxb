cmake_minimum_required(VERSION 3.8)
project(jxb_can)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PlanPose.srv"
)

install(PROGRAMS
  scripts/can_codec.py
  scripts/can_plan_node.py
  scripts/plan_pose.py
  scripts/check_plan.py
  scripts/fake_arm.py
  scripts/random_move.py
  scripts/dance.py
  scripts/vision_socket_test.py
  scripts/move_tool.py
  scripts/test_can_codec.py
  scripts/face_track.py
  scripts/track_self_test.py
  scripts/fake_face_keys.py
  scripts/test_face_track.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

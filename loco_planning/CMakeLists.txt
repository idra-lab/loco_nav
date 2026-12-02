cmake_minimum_required(VERSION 3.8)
project(loco_planning)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Reference.msg"
  DEPENDENCIES std_msgs
)

# executables (ros2 run loco_planning <script>.py)
install(PROGRAMS
  scripts/controller.py
  scripts/spawn_controllers.py
  scripts/planner_base.py
  scripts/planner_rrt.py
  scripts/planner_voronoi.py
  DESTINATION lib/${PROJECT_NAME}
)

# python modules imported by the scripts (same folder as the executables, like in the source tree)
install(FILES
  scripts/params.py
  scripts/unicycle.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY scripts/utils scripts/geometry scripts/controllers scripts/planners
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

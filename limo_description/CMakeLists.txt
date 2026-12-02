cmake_minimum_required(VERSION 3.8)
project(limo_description)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/remote_bringup.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch meshes urdf rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

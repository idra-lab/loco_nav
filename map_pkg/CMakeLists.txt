cmake_minimum_required(VERSION 3.8)
project(map_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(obstacles_msgs REQUIRED)
find_package(tf2 REQUIRED)

include_directories(include)

set(DEPS rclcpp std_msgs geometry_msgs visualization_msgs obstacles_msgs tf2)
foreach(node send_obstacles send_gates send_victims send_borders send_timeout)
  add_executable(${node} src/${node}.cpp src/utilities.cpp)
  ament_target_dependencies(${node} ${DEPS})
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(PROGRAMS
  scripts/spawn_obstacles.py
  scripts/spawn_gates.py
  scripts/spawn_borders.py
  scripts/create_map_pgm.py
  scripts/generate_config_file.py
  scripts/ground_truth_odom.py
  scripts/save_map.py
  scripts/convert_labyrinth_map.py
  DESTINATION lib/${PROJECT_NAME}
)
# python modules imported by the scripts above
install(FILES
  scripts/geo_utility.py
  scripts/gazebo_spawn.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch scripts models maps config worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

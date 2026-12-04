cmake_minimum_required(VERSION 3.8)
project(homework_demo)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/run_vehicle_adapter.py # provided
  scripts/planner_node.py # yours
  scripts/waypoint_follower.py # yours
  scripts/flight_logger.py
  scripts/path_publisher.py
  DESTINATION lib/${PROJECT_NAME})
add_executable(cpp_subscriber src/cpp_subscriber.cpp)
target_compile_features(cpp_subscriber PUBLIC cxx_std_17)
ament_target_dependencies(cpp_subscriber rclcpp std_msgs)
install(TARGETS cpp_subscriber DESTINATION lib/${PROJECT_NAME})
ament_package()

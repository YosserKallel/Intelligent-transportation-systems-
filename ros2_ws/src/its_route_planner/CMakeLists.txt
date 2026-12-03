cmake_minimum_required(VERSION 3.8)
project(its_route_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(its_interfaces REQUIRED)

include_directories(include)

add_executable(route_planner_node src/route_planner_node.cpp)
ament_target_dependencies(route_planner_node rclcpp its_interfaces)

install(TARGETS
  route_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()

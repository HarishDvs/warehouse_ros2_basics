cmake_minimum_required(VERSION 3.8)
project(warehouse_basics)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(warehouse_interfaces REQUIRED)

set(deps
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${warehouse_interfaces_TARGETS}
)

add_executable(amr_node src/amr_node.cpp)
target_link_libraries(amr_node ${deps})

add_executable(task_dispatcher src/task_dispatcher.cpp)
target_link_libraries(task_dispatcher ${deps})

install(TARGETS amr_node task_dispatcher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()

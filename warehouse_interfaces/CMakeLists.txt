cmake_minimum_required(VERSION 3.8)
project(warehouse_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Turns the .msg / .srv / .action files below into C++ and Python code.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotState.msg"
  "srv/GetBattery.srv"
  "action/GoToShelf.action"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

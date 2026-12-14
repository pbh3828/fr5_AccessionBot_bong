cmake_minimum_required(VERSION 3.8)
project(color_interfaces)

# 메시지 생성용 CMake 패키지. C++ 코드는 없다 (P04 7.1).
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ColorReading.msg"
  "msg/CellState.msg"
  "msg/TaskState.msg"
  "msg/Recipe.msg"
  "msg/RobotStatus.msg"
  "msg/GripperState.msg"
  "srv/Command.srv"
  "srv/FindRacks.srv"
  "srv/CheckSlot.srv"
  "srv/CheckFunnel.srv"
  "srv/Capture.srv"
  "srv/GetReading.srv"
  "srv/PlanRecipe.srv"
  "srv/FitModel.srv"
  "srv/GripperCommand.srv"
  "action/Skill.action"
  DEPENDENCIES builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

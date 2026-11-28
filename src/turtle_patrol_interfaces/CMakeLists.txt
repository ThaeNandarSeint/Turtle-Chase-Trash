cmake_minimum_required(VERSION 3.10)
project(turtle_patrol_interfaces)

# ament_cmake is the ROS 2 build system layer on top of CMake.
find_package(ament_cmake REQUIRED)
# rosidl_default_generators turns .msg/.srv files into C++, C and Python code.
find_package(rosidl_default_generators REQUIRED)

# Generate code for every interface in this package.
# TrashSpotArray uses TrashSpot from this same package, so no extra
# DEPENDENCIES are needed (they'd be listed here if we used e.g. geometry_msgs).
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrashSpot.msg"
  "msg/TrashSpotArray.msg"
  "srv/CollectTrash.srv"
  "srv/SetShape.srv"
)

# Lets packages that depend on us find the generated code at runtime.
ament_export_dependencies(rosidl_default_runtime)

ament_package()

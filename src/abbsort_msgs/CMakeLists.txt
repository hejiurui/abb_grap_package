cmake_minimum_required(VERSION 3.8)
project(abbsort_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(abbsort_msgs
  msg/DetectedParcel.msg
  msg/WeightResult.msg
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()

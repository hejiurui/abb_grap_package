cmake_minimum_required(VERSION 3.8)
project(abbsort_gazebo)
find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

add_library(abbsort_conveyor_system SHARED src/conveyor_system.cpp)
target_link_libraries(abbsort_conveyor_system
  ignition-gazebo6::ignition-gazebo6
  ignition-transport11::ignition-transport11
  ignition-msgs8::ignition-msgs8)
target_compile_features(abbsort_conveyor_system PRIVATE cxx_std_17)

install(TARGETS abbsort_conveyor_system LIBRARY DESTINATION lib)
install(DIRECTORY worlds models launch DESTINATION share/${PROJECT_NAME})
ament_package()

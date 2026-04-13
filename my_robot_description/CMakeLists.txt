cmake_minimum_required(VERSION 3.0.2)
project(my_robot_description)

find_package(catkin REQUIRED COMPONENTS
  urdf
  xacro
  roscpp
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})


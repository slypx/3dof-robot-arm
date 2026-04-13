cmake_minimum_required(VERSION 3.0.2)
project(my_robot_moveit)

# -------- Language / compiler --------
add_compile_options(-std=c++14)

# -------- Catkin & deps --------
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  shape_msgs
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_msgs
  tf2_ros
  tf2_geometry_msgs
  pcl_ros
  pcl_conversions
)

# PCL (optional; used only if you build a cloud node)
find_package(PCL REQUIRED COMPONENTS common io filters)

catkin_package(
  CATKIN_DEPENDS
    roscpp rospy std_msgs std_srvs sensor_msgs geometry_msgs shape_msgs
    moveit_core moveit_ros_planning moveit_ros_planning_interface moveit_msgs
    tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions
)

include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

# -------- Build targets --------

add_executable(pick_place_node src/pick_place_node.cpp)
add_dependencies(pick_place_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pick_place_node ${catkin_LIBRARIES})

# Optional cloud node only if the source exists
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/cloud_filter_node.cpp")
  add_executable(cloud_filter_node src/cloud_filter_node.cpp)
  add_dependencies(cloud_filter_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(cloud_filter_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
  install(TARGETS cloud_filter_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

# -------- Install --------

install(TARGETS pick_place_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Install the Python teleop that you actually have (in src/)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/teleop_keyboard.py")
  catkin_install_python(PROGRAMS
    src/teleop_keyboard.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()

# Install shareable resources only if present (avoids OPTIONAL/PATTERN error)
foreach(dir launch config models web)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${dir}")
    install(DIRECTORY ${dir}/
      DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir}
      PATTERN ".svn" EXCLUDE
    )
  endif()
endforeach()


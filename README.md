# 3dof-robot-arm
ROS-based 3 DOF robot arm with URDF model, MoveIt configuration, RViz visualization, Gazebo support, and pick-and-place control.

# 3DOF Robot Arm (ROS + MoveIt)

This project contains a 3 DOF robot arm simulation using:

- URDF (robot description)
- MoveIt motion planning
- RViz visualization
- Gazebo integration
- Pick and place functionality

## Packages

### my_robot_description
Robot model, URDF, and objects.

### my_robot_moveit
MoveIt config, controllers, launch files, and scripts.

## Build

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash

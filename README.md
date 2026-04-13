# 3DOF Robot Arm (ROS + MoveIt + Gazebo)

<img width="1061" height="865" alt="Screenshot from 2025-10-09 12-23-15" src="https://github.com/user-attachments/assets/5cd42874-b370-4c04-86d9-250694e352bf" />

## 📌 Overview

This project implements a **3 Degree-of-Freedom (DOF) robotic arm** simulated using **ROS**, **Gazebo**, and **MoveIt!**.
It demonstrates motion planning, teleoperation, and pick-and-place manipulation in a realistic virtual environment.

This simulation-based approach allows you to **design, test, and validate a robotic system before building it in real life**, reducing cost, risk, and development time.

---

## 🤖 Robot Description

The robotic arm consists of:

* 3 DOF articulated arm
* 2 DOF parallel gripper
* Wrist-mounted RGB camera

Defined using:

* `three_dof_robot.urdf`
* `three_dof_arm.srdf`

The robot includes:

* Joint limits and dynamics
* Collision geometry
* ros_control transmissions
* Gazebo plugins for physics and grasping

---

## 🧠 System Architecture

### ROS Components

* `robot_state_publisher` → TF tree broadcasting
* `ros_control` → Joint controllers
* `MoveIt!` → Motion planning & inverse kinematics
* `RViz` → Visualization
* `Gazebo` → Physics simulation

---

## 🛠️ Features

### ✅ Motion Planning

* Pick-and-place using MoveIt!
* Collision-aware trajectory planning
* Inverse kinematics and trajectory execution

### 🎮 Teleoperation

* Keyboard control (`teleop_keyboard.py`)
* Web interface using rosbridge

### 📷 Sensor Integration

* Simulated RGB camera
* Live stream: `/camera/image_raw`

### 🧪 Simulation Environment

* Interactive objects for manipulation
* Realistic physics and collision handling
* Grasping using Gazebo plugin

---

## 🚀 How to Run

### 1. Build workspace

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 2. Launch simulation

```bash
roslaunch my_robot_moveit demo_gazebo.launch
```

### 3. Run pick & place

```bash
rosrun my_robot_moveit pick_place_node
```

### 4. Teleoperation (optional)

```bash
rosrun my_robot_moveit teleop_keyboard.py
```

---

## 📂 Project Structure

```text
my_robot_description/
  ├── urdf/
  ├── launch/

my_robot_moveit/
  ├── config/
  ├── launch/
  ├── src/
  ├── scripts/
  ├── rviz/
```

---

## 🎯 Purpose

This project demonstrates how robotic systems can be **developed and validated entirely in simulation before physical implementation**.

It provides a foundation for:

* Robotics research and education
* Motion planning experimentation
* Teleoperation system design
* Transitioning simulation models to real robotic hardware

---

## 📚 Technologies Used

* ROS (Robot Operating System)
* MoveIt!
* Gazebo
* RViz
* ros_control
* rosbridge

---

## 👨‍💻 Author

slypx

---

## 📜 License

MIT License

# Localization and Mapping of Autonomous Robots using Thermal-LiDAR Fusion
[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/index.html)
[![Gazebo](https://img.shields.io/badge/Simulator-Gazebo-orange)](https://gazebosim.org/)
[![SLAM](https://img.shields.io/badge/Algorithm-SLAM%20Toolbox-green)](https://github.com/SteveMacenski/slam_toolbox)

## 📌 Project Overview
This repository contains the software architecture for an autonomous robotic system designed for **Simultaneous Localization and Mapping (SLAM)** in degraded visibility environments (smoke, fog, and zero-light). 
By fusing **3D LiDAR point clouds** with **Infrared (Thermal) data**, the system maintains high-accuracy localization where standard visual or LiDAR sensors struggle. This research was developed at **Amity University Rajasthan**.

## 📄 Publication
This work has been published in IEEE Xplore:
**[Localization and Mapping of Autonomous Robots using Thermal-LiDAR Fusion](https://ieeexplore.ieee.org/document/11517933)**

## 📂 Repository Structure
- **ros_ws/**: The core ROS2 workspace containing the `my_bot` description, fusion logic nodes, and sensor configurations.
- **rack_model/**: Custom-built Gazebo assets for simulating industrial/warehouse environments for sensor stress-testing.
- **dashboard/**: Monitoring interface for real-time visualization of fused sensor data and system telemetry.
- **install.sh & backup.sh**: Automation scripts for environment setup and workspace maintenance.

## 🚀 Key Technical Features
- **Hybrid Sensor Fusion:** Real-time synchronization of LiDAR depth data and Thermal heat signatures.
- **Improved Localization:** Integration of an Extended Kalman Filter (EKF) to reduce odometry drift by an estimated **35%**.
- **ROS2 Navigation Stack:** Utilization of `Nav2` for path planning and `SLAM Toolbox` for occupancy grid mapping.
- **Validated Results:** Achieved **94.2% mapping accuracy** in high-particle (smoke) simulations.

## 🛠️ Setup & Installation
1. **Clone the Repo:**
```bash
   git clone https://github.com/udgithubit/Major_Project_ROS2_LiDAR_Sensor.git
   cd Major_Project_ROS2_LiDAR_Sensor
```
2. **Install ROS packages** (ROS 2 Humble already installed):
```bash
   sudo rosdep init   # first time only
   rosdep update
   rosdep install --from-paths ros_ws/src --ignore-src -y
```
   `./install.sh` restores the full package list from the original development machine instead.
3. **Build & Source:**
```bash
   cd ros_ws
   colcon build --symlink-install
   source install/setup.bash
```
4. **Run:** see `info.txt` for the terminal-by-terminal run steps.

### Workspace layout
```
ros_ws/
  src/my_bot/           ROS 2 package (ament_cmake)
    description/        robot URDF/xacro (chassis, LiDAR, camera, Gazebo plugins)
    launch/             launch_sim.launch.py (Gazebo + robot), rsp.launch.py
    config/             slam_toolbox params, controllers, RViz configs
    worlds/             obstacle.world, obstacle2.world
    map/                saved occupancy map (my_map.yaml/.pgm)
  *.sh                  helper scripts (launch, slam, rosbridge, web video, teleop)
dashboard/              React + Vite web dashboard (src/, public/)
```

## 👥 Project Contributors
This project is a collaborative research effort by students of the **Department of Computer Science & Engineering, Amity University Rajasthan** (2025-26):
* **Unmona Das**
* **Ananya Pandey**
* **Mudit Mehta**
* **Nayonika Pal**
* **Aftab Kahn**

**Supervised by:** Dr. Sunil Pathak

## 📜 Acknowledgments
Special thanks to the Amity School of Engineering & Technology (ASET) for providing the resources and guidance for this research.

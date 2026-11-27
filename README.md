# Distributed Edge-AI Robotic Arm for Autonomous Object Sorting

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-blue.svg)](https://docs.ros.org/)
[![Gazebo](https://img.shields.io/badge/Simulation-Gazebo%20Fortress-orange.svg)](https://gazebosim.org/)
[![Hardware](https://img.shields.io/badge/Hardware-Qualcomm%20RUBIK%20Pi%203-purple.svg)](https://www.thundercomm.com/)
[![Perception](https://img.shields.io/badge/Edge%20AI-YOLOv8-green.svg)](https://github.com/ultralytics/ultralytics)
[![License](https://img.shields.io/badge/License-Apache%202.0-yellow.svg)](LICENSE)

An end-to-end distributed **Hardware-in-the-Loop (HIL)** robotics system integrating a 4-DOF manipulator with deep-learning-based perception on physical Qualcomm edge silicon.

The architecture decouples heavy vision processing from the real-time robot controller:
* **Host Laptop (Ubuntu 22.04 / ROS 2 Humble):** Runs Gazebo Fortress physics simulation, inverse kinematics, and joint trajectory control.
* **Edge Companion (Qualcomm RUBIK Pi 3 / Ubuntu 24.04 / ROS 2 Jazzy):** Executes real-time YOLOv8 object localization and chromatic classification.
* **Distributed Transport:** Low-latency peer-to-peer data streaming using **Eclipse CycloneDDS** over an isolated network domain (`ROS_DOMAIN_ID=42`).

---

## 🛠️ System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    LAPTOP (Host Controller)                 │
│  OS: Ubuntu 22.04 LTS | ROS 2 Humble                        │
│                                                             │
│  • Gazebo Fortress Simulation (Physics & World)             │
│  • Simulated Overhead RGB Camera (Bridge)                   │
│  • ros2_control (Joint Trajectory Controllers)              │
│  • pick_and_place_node (IK & Analytical Motion Planning)    │
└──────────────────────────────┬──────────────────────────────┘
                               │
               WiFi (UDP Multicast via DDS)
               ROS_DOMAIN_ID=42 | CycloneDDS
                               │
┌──────────────────────────────▼──────────────────────────────┐
│             QUALCOMM RUBIK Pi 3 (Edge Perception)           │
│  OS: Ubuntu 24.04 LTS (aarch64) | ROS 2 Jazzy              │
│                                                             │
│  • edge_yolo_detector.py                                    │
│  • Deep Learning Model: Ultralytics YOLOv8-nano             │
│  • Hybrid Chromatic Classifier & World Pose Projection      │
└─────────────────────────────────────────────────────────────┘
```

---

## 📦 Project Structure

```text
├── edge_node/                   # Qualcomm RUBIK Pi 3 edge perception code
│   └── edge_yolo_detector.py    # YOLOv8 + ROS 2 Jazzy detection node
├── ros2_ws/                     # ROS 2 Humble workspace
│   ├── src/
│   │   ├── colour_sorting_description/  # URDF / Xacro, RViz config & meshes
│   │   ├── colour_sorting_gazebo/       # Gazebo worlds & launch files
│   │   ├── colour_detection/            # OpenCV baseline detector
│   │   └── pick_and_place/              # Autonomous IK state machine node
│   └── start_sim.sh             # Master simulator launch script
├── docs/                        # Engineering design & HIL reports
├── requirements.txt             # Python dependencies
├── .gitignore
├── LICENSE
└── README.md
```

---

## 🚀 Quickstart Guide

### 1. Host Setup (Laptop - ROS 2 Humble)
```bash
# Clone the repository
git clone https://github.com/DivyaVijaykumar927/edge-ai-robot-arm-sorting.git
cd edge-ai-robot-arm-sorting/ros2_ws

# Install dependencies and build
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2. Edge Setup (Qualcomm RUBIK Pi 3 - ROS 2 Jazzy)
```bash
# Set up isolated Python environment
cd ~/robotic_arm/yolomodel
python3 -m venv --system-site-packages yolo_env
source yolo_env/bin/activate
pip install -r requirements.txt
```

---

## 🚦 Execution

### Terminal 1: Edge Perception (On RUBIK Pi 3 via SSH)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/jazzy/setup.bash
source ~/robotic_arm/yolomodel/yolo_env/bin/activate
python3 edge_node/edge_yolo_detector.py
```

### Terminal 2: Simulation & Physics (On Laptop)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd edge-ai-robot-arm-sorting/ros2_ws
source /opt/ros/humble/setup.bash
./start_sim.sh
```

### Terminal 3: Autonomous Motion Controller (On Laptop)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd edge-ai-robot-arm-sorting/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run pick_and_place pick_and_place_node
```

---

## 🔬 Key Technical Features

1. **Hardware-in-the-Loop (HIL) Decoupling:** Vision inference is fully offloaded to embedded ARM silicon, preventing non-deterministic latency spikes from jittering 1 kHz robot joint controllers.
2. **Cross-Distro ROS 2 Interoperability:** Uses OMG-compliant **Eclipse CycloneDDS** to bridge ROS 2 Humble (Laptop) and ROS 2 Jazzy (RUBIK Pi 3).
3. **Multi-Stage Analytical IK:** Uses geometric inverse kinematics with a strict vertical pitch constraint ($q_2 + q_3 + q_4 = 180^\circ$) to ensure robust top-down object grasps.
4. **Edge Acceleration Ready:** Compatible with ONNX Runtime and Qualcomm Neural Processing SDK (QNN) for INT8 quantization on the Hexagon NPU.

---

## 📜 License
Distributed under the Apache 2.0 License. See `LICENSE` for details.

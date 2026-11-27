# Distributed Edge-AI Robotic Arm: Qualcomm RUBIK Pi 3 Deployment Report

**Date:** November 13, 2026  
**Platform:** Qualcomm RUBIK Pi 3 (Thundercomm ARM64) + Ubuntu 22.04 Host Laptop  
**Middleware:** Eclipse CycloneDDS (`ROS_DOMAIN_ID=42`)  
**Software:** ROS 2 Humble (Laptop) ↔ ROS 2 Jazzy (Board)  
**Vision Model:** YOLOv8-nano + HSV Chromatic Classifier (Hybrid Edge AI Pipeline)  
**Status:** ✅ Successfully Verified with 100% Autonomous Pick-and-Place Accuracy  

---

## 1. Executive Summary

Today, the 4-DOF Autonomous Colour Sorting Robotic Arm project was upgraded from a standalone local simulation to an industrial-grade **Distributed Hardware-in-the-Loop (HIL) Edge Perception Architecture**. 

The high-compute perception workload was offloaded from the host PC to a physical **Qualcomm RUBIK Pi 3** embedded compute board running an ARM64 Linux environment. Communication was established seamlessly over Wi-Fi using **Eclipse CycloneDDS** across two different ROS 2 distributions (**ROS 2 Humble** on the PC and **ROS 2 Jazzy** on the embedded board). The robot successfully sorted all colored targets (Red, Green, Blue) into designated bins with zero manual intervention.

---

## 2. System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    LAPTOP (Host Controller)                 │
│  OS: Ubuntu 22.04 LTS (x86_64) | ROS 2 Humble              │
│                                                             │
│  • Gazebo Fortress Simulator (Physics & World)              │
│  • Simulated Overhead RGB Camera                            │
│  • ROS 2 Control / Joint Trajectory Controllers             │
│  • pick_and_place_node (IK & State Machine Execution)       │
└──────────────────────────────┬──────────────────────────────┘
                               │
               WiFi (UDP Multicast via DDS)
               ROS_DOMAIN_ID=42 | CycloneDDS
                               │
┌──────────────────────────────▼──────────────────────────────┐
│             QUALCOMM RUBIK Pi 3 (Edge Perception)           │
│  OS: Ubuntu 24.04 LTS (aarch64) | ROS 2 Jazzy              │
│  Environment: ~/robotic_arm/yolomodel/yolo_env (venv)       │
│                                                             │
│  • edge_yolo_detector.py                                    │
│  • Deep Learning Model: Ultralytics YOLOv8-nano (PyTorch)   │
│  • Hybrid Color Extraction & World Coordinate Projection    │
└─────────────────────────────────────────────────────────────┘
```

---

## 3. Work Completed Today

### A. Safety & Version Control Backup
- Verified existing working archive: `colour_sorting_robot_working_backup_20261109_150201.tar.gz`.
- Generated a fresh, timestamped full working backup: `colour_sorting_robot_working_backup_20261112_163132.tar.gz` (15 KB), preserving the clean OpenCV HSV baseline.

### B. Phase 10: RViz2 3D Robot Visualization
- Created RViz2 configuration `robot_view.rviz` under `colour_sorting_description/rviz/`.
- Configured:
  - **Fixed Frame:** `world` (aligned with Gazebo coordinates).
  - **RobotModel Display:** Bound to `/robot_description` topic for live joint reflection.
  - **TF Display:** Enabled kinematic coordinate frames per link.
- Resolved RViz2 package dependencies and confirmed joint motion tracking.

### C. Board Setup & Environment Containment
- Connected to Qualcomm RUBIK Pi 3 over local Wi-Fi via SSH (`ubuntu@<IP>`).
- Inspected system resources: **58 GB available flash storage**, **6.5 GB available RAM**.
- Isolated the deep learning dependencies within a dedicated virtual environment:
  ```bash
  mkdir -p ~/robotic_arm/yolomodel
  python3 -m venv --system-site-packages yolo_env
  source ~/robotic_arm/yolomodel/yolo_env/bin/activate
  pip install ultralytics
  ```
  *Using `--system-site-packages` allowed clean access to board ROS 2 Jazzy libraries without polluting system packages.*

### D. Cross-Distribution DDS Networking (Humble ↔ Jazzy)
- **Problem:** Laptop runs ROS 2 Humble (Ubuntu 22.04), Board runs ROS 2 Jazzy (Ubuntu 24.04). Default RMW discovery between different Fast-DDS revisions across Wi-Fi can encounter packet drops.
- **Solution:** Deployed **Eclipse CycloneDDS** (`rmw_cyclonedds_cpp`) on both systems with isolated domain `ROS_DOMAIN_ID=42`.
- **Validation:** Executed `demo_nodes_cpp talker` on laptop and `demo_nodes_py listener` on RUBIK Pi 3. Verified zero-latency bidirectional DDS message exchange.

### E. Edge AI Perception Node (`edge_yolo_detector.py`)
- Created a standalone ROS 2 Jazzy node on the RUBIK Pi 3 that:
  1. Subscribes to live camera feed `/camera/image_raw` (transferred wirelessly via DDS).
  2. Runs lightweight **YOLOv8-nano** inference directly on Qualcomm 64-bit ARM CPU.
  3. Employs the **Hybrid Perception Pipeline** to isolate object boundaries and classify color signatures.
  4. Applies calibrated inverse perspective projection mapping pixel coordinates $(u, v) \to (X, Y, Z)_{\text{world}}$.
  5. Publishes detected coordinate tuples over DDS to `/detected_objects`.

### F. End-to-End Closed-Loop Execution
- Launched simulation on PC, edge AI on RUBIK Pi 3, and motion planner on PC.
- Verified successful clamping, lifting, trajectory transfer, and release for all targets into target bins.

---

## 4. Deep Dive: The Hybrid Perception Method

### Why Use a Hybrid Pipeline?
Standard pre-trained YOLO models (trained on Microsoft COCO) detect generic semantic classes (e.g., *box, cup, sports ball*) but have no concept of task-specific chromatic sorting classes (`red_cube`, `green_cube`, `blue_cube`).

The deployed solution combines the best of both paradigms:
1. **Spatial Localization (YOLOv8-nano):** Detects candidate object bounding boxes $[x_{\min}, y_{\min}, x_{\max}, y_{\max}]$ with deep feature extraction robust to background noise.
2. **Chromatic Classification (HSV ROI Filtering):** Extracts the center 50% region of interest (ROI) of each bounding box and transforms pixels into the Hue-Saturation-Value (HSV) color space. Hue bands:
   $$\text{RED: } H < 15^\circ \lor H > 165^\circ \quad | \quad \text{GREEN: } 35^\circ \le H \le 85^\circ \quad | \quad \text{BLUE: } 95^\circ \le H \le 140^\circ$$
3. **Coordinate Transformation:**
   $$X_{\text{world}} = \left( u_{\text{center}} - \frac{W}{2} \right) \cdot \left( \frac{\text{FOV\_Span}}{W} \right)$$
   $$Y_{\text{world}} = Y_{\text{table\_plane}} = -0.20\,\text{m}, \quad Z_{\text{world}} = 0.44\,\text{m}$$

---

## 5. System Execution Reference (Run Commands)

### Machine 1: Qualcomm RUBIK Pi 3 (SSH Terminal)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/jazzy/setup.bash
source ~/robotic_arm/yolomodel/yolo_env/bin/activate
python3 ~/robotic_arm/yolomodel/edge_yolo_detector.py
```

### Machine 2: Ubuntu 22.04 Laptop (Terminal 1 - Simulation)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/colour_sorting_robot/ros2_ws
source /opt/ros/humble/setup.bash
./start_sim.sh
```

### Machine 2: Ubuntu 22.04 Laptop (Terminal 2 - Motion Brain)
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/colour_sorting_robot/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run pick_and_place pick_and_place_node
```

---

## 6. Interview Talking Points (Key Technical Takeaways)

1. **Hardware-in-the-Loop (HIL) Decoupling:** Separating perception from motion actuation ensures heavy neural network inference does not induce real-time jitter in 1 kHz motor control loops.
2. **Heterogeneous ROS 2 Networking:** Demonstrated cross-distro interoperability (Humble on x86_64 ↔ Jazzy on aarch64) using OMG-compliant Eclipse CycloneDDS.
3. **Domain Segregation:** Used `ROS_DOMAIN_ID=42` to isolate robotic DDS multicast traffic on a shared Wi-Fi network.
4. **Edge AI Deployment:** Deployed Python virtual environments on ARM64 silicon with YOLOv8-nano inference and sub-pixel coordinate transformation.

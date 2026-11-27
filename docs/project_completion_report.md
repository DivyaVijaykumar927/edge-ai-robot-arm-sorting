# Autonomous 4-DOF Colour Sorting Robotic Arm

![Sorting Success](/home/divya/.gemini/antigravity/brain/2a104ab6-9f4b-420c-98de-e177eff270d0/sorting_success.png)

> [!NOTE]
> **Project Status: COMPLETE & VERIFIED (100% Success)**  
> All three cubes (**Red, Green, Blue**) are autonomously detected using computer vision, grasped using physical friction and vertical kinematics, transferred across the workspace, and sorted into their corresponding colored bins with the robot returning safely to Home.

---

## 1. System Architecture

```mermaid
flowchart TD
    subgraph SENSING["1. Computer Vision & Perception"]
        CAM["Overhead RGB Camera<br/>(640x480 @ 30 FPS)"] -->|/camera/image_raw| BR["ros_gz_image Bridge"]
        BR -->|Image message| DET["colour_detector Node<br/>(OpenCV HSV Thresholding)"]
        DET -->|Centroid & Table Coordinates| OBJ["/detected_objects<br/>(JSON: color, X, Y)"]
    end

    subgraph PLANNING["2. Autonomous Sequencer & Kinematics"]
        OBJ --> PNP["pick_and_place_node<br/>(Finite State Machine)"]
        PNP --> IK["Vertical 4-DOF Inverse Kinematics<br/>(q2 + q3 + q4 = 180 deg)"]
    end

    subgraph ACTUATION["3. Physics Simulation & Control"]
        IK -->|/arm_controller/joint_trajectory| AC["JointTrajectoryController<br/>(gz_ros2_control)"]
        PNP -->|/gripper_controller/joint_trajectory| GC["Gripper Position Controller<br/>(Wide Clamping Pads)"]
        AC --> SIM["Gazebo Fortress 3D Physics<br/>(colour_sorting.world)"]
        GC --> SIM
    end
```

---

## 2. Key Package Breakdown

| Package | Purpose | Key Files |
| :--- | :--- | :--- |
| **`colour_sorting_description`** | Robot modeling, joint definitions, URDF, Xacro, controllers config | [`robot_arm.urdf.xacro`](file:///home/divya/colour_sorting_robot/ros2_ws/src/colour_sorting_description/urdf/robot_arm.urdf.xacro)<br/>[`controllers.yaml`](file:///home/divya/colour_sorting_robot/ros2_ws/src/colour_sorting_description/config/controllers.yaml) |
| **`colour_sorting_gazebo`** | Tabletop world, low-profile sorting trays, cubes with friction | [`colour_sorting.world`](file:///home/divya/colour_sorting_robot/ros2_ws/src/colour_sorting_gazebo/worlds/colour_sorting.world) |
| **`colour_detection`** | OpenCV HSV color segmentation, bounding boxes, coordinate mapping | [`colour_detector.py`](file:///home/divya/colour_sorting_robot/ros2_ws/src/colour_detection/colour_detection/colour_detector.py) |
| **`pick_and_place`** | Multi-stage sequencer (Approach, Grasp, Lift, Transfer, Release, Home) | [`pick_and_place_node.py`](file:///home/divya/colour_sorting_robot/ros2_ws/src/pick_and_place/pick_and_place/pick_and_place_node.py) |

---

## 3. Mathematical & Kinematic Foundations

### A. Link Dimensions
* **Base Height:** $0.04\text{ m}$ (Cylinder radius: $0.04\text{ m}$)
* **Shoulder Turret Column:** $0.08\text{ m}$ ($z_{shoulder} = 0.545\text{ m}$, providing $8\text{ cm}$ clearance above base)
* **Forearm Length ($L_1$):** $0.16\text{ m}$
* **Wrist Link Length ($L_2$):** $0.12\text{ m}$
* **Gripper to Finger Center ($L_3$):** $0.04\text{ m}$
* **Total Max Reach:** $0.32\text{ m}$

### B. Vertical Grasping Condition
To ensure the gripper approaches the tabletop at an exact $90^\circ$ angle without tilting or knocking the cubes:
$$\theta_{pitch} = q_2 + q_3 + q_4 = 180^\circ = \pi\text{ rad}$$
$$\vec{z}_{gripper} = [0, 0, -1]^T\quad (\text{Pointing straight down})$$

### C. Joint Limits & Multi-Turn Base
* **`joint1_base`:** Expanded to $[-6.28, +6.28]\text{ rad}$ ($[-360^\circ, +360^\circ]$) to allow the arm to take the direct $127^\circ$ shortest path to the Red bin without swinging $233^\circ$ around the front of the table.
* **`joint2_shoulder`:** $[-2.5, +2.5]\text{ rad}$
* **`joint3_elbow`:** $[-2.5, +2.5]\text{ rad}$
* **`joint4_wrist`:** $[-2.5, +2.5]\text{ rad}$ (Pitch axis `0 1 0`)

---

## 4. Key Engineering Fixes Solved Today

1. **Forearm Hitting Base:** Elevated the shoulder turret column from $4\text{ cm}$ to $8\text{ cm}$ and slimmed the base cylinder from $5\text{ cm}$ to $4\text{ cm}$, giving $8\text{ cm}$ of clear air space.
2. **Wrist Pitch Integration:** Changed Joint 4 from a Yaw joint to a Wrist Pitch joint, allowing independent vertical alignment ($q_2 + q_3 + q_4 = 180^\circ$).
3. **Gripper Squeeze & Surface Friction:** Replaced needle fingers with wide $2.5\text{ cm} \times 4.0\text{ cm}$ flat clamping pads with $\mu = 100.0$ surface friction.
4. **Low-Profile Sorting Trays:** Lowered bin wall height from $5.0\text{ cm}$ to $1.8\text{ cm}$ ($18\text{ mm}$), preventing any collision with the arm during swing-over.
5. **Cube Placement Optimization:** Moved cubes from $14\text{ cm}$ to $20\text{ cm}$ ($Y = -0.20\text{ m}$), placing them right in the sweet spot of the robot's workspace envelope ($q_3 = 76^\circ$ instead of heavily folded $115^\circ$).
6. **Direct Bin Trajectory:** Fixed Red cube drop trajectory to rotate $-127^\circ$ directly into the Red bin instead of swinging $233^\circ$ across the Blue bin.

---

## 5. Execution Reference

### Terminal 1: Full Simulation Stack
```bash
cd ~/colour_sorting_robot/ros2_ws
./start_sim.sh
```

### Terminal 2: Autonomous Sequencer
```bash
source /opt/ros/humble/setup.bash
cd ~/colour_sorting_robot/ros2_ws
source install/setup.bash
ros2 run pick_and_place pick_and_place_node
```

---

## 6. Project Backup Archive

The entire working source code, launcher script, and configurations have been permanently archived at:
```text
/home/divya/colour_sorting_robot/colour_sorting_robot_working_backup_20261109_150158.tar.gz
```
*(Can be unpacked anytime using `tar -xzvf ...`)*

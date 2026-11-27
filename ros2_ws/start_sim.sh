#!/bin/bash
source /opt/ros/humble/setup.bash
cd ~/colour_sorting_robot/ros2_ws
source install/setup.bash

export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:$IGN_GAZEBO_SYSTEM_PLUGIN_PATH

echo "[1/5] Starting robot_state_publisher..."
ros2 run robot_state_publisher robot_state_publisher src/colour_sorting_description/urdf/robot_arm.urdf &
PID_RSP=$!
sleep 2

echo "[2/5] Starting Gazebo Fortress..."
ign gazebo -r src/colour_sorting_gazebo/worlds/colour_sorting.world &
PID_GZ=$!
sleep 6

echo "[3/5] Spawning robot and activating controllers..."
ros2 run ros_gz_sim create -world colour_sorting_world -file src/colour_sorting_description/urdf/robot_arm.urdf -name colour_sorting_robot -x 0 -y 0 -z 0
sleep 2
ros2 control load_controller --set-state active joint_state_broadcaster
ros2 control load_controller --set-state active arm_controller
ros2 control load_controller --set-state active gripper_controller

echo "[4/5] Starting camera bridge..."
ros2 run ros_gz_image image_bridge /camera/image_raw &
PID_BR=$!
sleep 2

echo "[5/5] Starting colour detector..."
ros2 run colour_detection colour_detector &
PID_CD=$!

echo "=========================================="
echo " Simulation is fully running!"
echo " Press Ctrl+C anytime to stop everything."
echo "=========================================="

trap "kill $PID_RSP $PID_GZ $PID_BR $PID_CD $(pgrep -f 'ign gazebo'); exit" INT TERM
wait

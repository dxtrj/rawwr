#!/bin/bash

set -e

cd /home/thesis/thesis_ws

source /opt/ros/jazzy/setup.bash
source /home/thesis/thesis_ws/install/setup.bash

export ROS_DOMAIN_ID=7
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY

LOG_DIR=/home/thesis/thesis_ws/final_logs
mkdir -p $LOG_DIR

MAP_NAME="${1:-test_map}"
MAP_OUT="/home/thesis/thesis_ws/maps/$MAP_NAME"

echo "Stopping old nodes..."
sudo systemctl stop thesis_robot.service 2>/dev/null || true
pkill -f sllidar || true
pkill -f rplidar || true
pkill -f rf2o || true
pkill -f slam_toolbox || true
pkill -f motor_uart_bridge || true
pkill -f static_transform_publisher || true

sleep 2

echo "Starting mapping stack..."

echo "1. Starting RPLIDAR A3..."
ros2 launch sllidar_ros2 sllidar_a3_launch.py \
  > $LOG_DIR/lidar.log 2>&1 &
LIDAR_PID=$!

sleep 4

echo "2. Starting static TF: base_link -> laser (180 deg - LiDAR mounted backwards)..."
ros2 run tf2_ros static_transform_publisher 0 0 0.02 3.14159 0 0 base_link laser \
  > $LOG_DIR/static_tf_laser.log 2>&1 &
TF_LASER_PID=$!

ros2 run tf2_ros static_transform_publisher 0 0 0.02 3.14159 0 0 base_link laser_frame \
  > $LOG_DIR/static_tf_laser_frame.log 2>&1 &
TF_LASER_FRAME_PID=$!

sleep 1

echo "3. Starting motor UART bridge..."
ros2 run thesis_nav motor_uart_bridge_fixed --ros-args -p port:=/dev/ttyAMA0 \
  > $LOG_DIR/motor_bridge.log 2>&1 &
MOTOR_PID=$!

sleep 2

echo "4. Starting RF2O laser odometry (odom -> base_link)..."
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  > $LOG_DIR/rf2o.log 2>&1 &
RF2O_PID=$!

sleep 3

echo "5. Starting SLAM Toolbox (online async mapping)..."
ros2 run slam_toolbox async_slam_toolbox_node \
  --ros-args \
  -p use_sim_time:=false \
  -p odom_frame:=odom \
  -p map_frame:=map \
  -p base_frame:=base_link \
  -p scan_topic:=/scan \
  -p mode:=mapping \
  > $LOG_DIR/slam.log 2>&1 &
SLAM_PID=$!

sleep 3

echo ""
echo "=============================================="
echo "MAPPING STACK STARTED"
echo "=============================================="
echo "Map will be saved to: ${MAP_OUT}"
echo ""
echo "On your laptop:"
echo "  1. Open RViz (Fixed Frame = map)"
echo "  2. Add: Map(/map), LaserScan(/scan), TF"
echo "  3. Drive the robot around the test environment manually"
echo "     using cmd_vel to cover all areas you want mapped"
echo ""
echo "Drive the robot manually with:"
echo "  ros2 run teleop_twist_keyboard teleop_twist_keyboard \\"
echo "    --ros-args --remap cmd_vel:=/cmd_vel"
echo ""
echo "When done mapping, save the map (run in another terminal):"
echo "  ros2 run nav2_map_server map_saver_cli -f ${MAP_OUT}"
echo ""
echo "Press CTRL+C to stop mapping."
echo "=============================================="

cleanup() {
  echo ""
  echo "Stopping mapping stack..."
  kill $LIDAR_PID $TF_LASER_PID $TF_LASER_FRAME_PID $MOTOR_PID $RF2O_PID $SLAM_PID 2>/dev/null || true
  echo "Stopped."
}

trap cleanup INT

wait

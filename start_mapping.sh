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
pkill -f rplidar_node      || true
pkill -f rf2o_laser_odometry || true
pkill -f slam_toolbox      || true
pkill -f motor_uart_bridge || true
pkill -f actuator_uart_bridge || true
pkill -f static_transform_publisher || true
pkill -f slam_wander       || true
pkill -f goal_nav_server   || true
# When MANAGED=1 (called from dashboard_server), keep rosbridge + pose_broadcaster
if [ "${MANAGED:-0}" = "0" ]; then
  pkill -f rosbridge       || true
  pkill -f pose_broadcaster || true
  pkill -f "http.server"   || true
fi

sleep 2

echo "Starting mapping stack..."

echo "1. Starting RPLIDAR A3..."
ros2 launch rplidar_ros rplidar_a3_launch.py serial_port:=/dev/rplidar \
  > $LOG_DIR/lidar.log 2>&1 &
LIDAR_PID=$!

sleep 4

echo "2. Starting static TF: base_link -> laser (180 deg - LiDAR mounted backwards)..."
ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser \
  > $LOG_DIR/static_tf_laser.log 2>&1 &
TF_LASER_PID=$!

ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser_frame \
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
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:=/home/thesis/thesis_ws/config/slam_params.yaml \
  > $LOG_DIR/slam.log 2>&1 &
SLAM_PID=$!

sleep 3

if [ "${NO_WANDER:-0}" = "0" ]; then
echo "6. Starting autonomous wander (LiDAR-based exploration)..."
ros2 run thesis_nav slam_wander \
  --ros-args \
  -p front_center_deg:=0.0 \
  -p stop_distance:=0.55 \
  -p forward_speed:=0.18 \
  -p turn_speed:=0.45 \
  > $LOG_DIR/slam_wander.log 2>&1 &
WANDER_PID=$!
else
  echo "6. Skipping wander (NO_WANDER=1 — manual drive mode)"
  WANDER_PID=""
fi

sleep 1

# When run standalone (not from dashboard), start rosbridge + dashboard server
if [ "${MANAGED:-0}" = "0" ]; then
  echo "Starting rosbridge WebSocket server..."
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    > $LOG_DIR/rosbridge.log 2>&1 &
  BRIDGE_PID=$!
  sleep 2
  echo "Starting pose broadcaster..."
  python3 /home/raspi/rbot/RAWI-/pose_broadcaster.py \
    > $LOG_DIR/pose_broadcaster.log 2>&1 &
  POSE_PID=$!
  echo "Starting dashboard server..."
  ACTIVE_MAP="$MAP_NAME" python3 /home/raspi/rbot/RAWI-/dashboard_server.py \
    > $LOG_DIR/dashboard.log 2>&1 &
  DASH_PID=$!
fi

echo ""
echo "=============================================="
echo "AUTONOMOUS MAPPING STARTED"
echo "=============================================="
echo "The robot will explore automatically."
echo "Map will be saved to: ${MAP_OUT}"
echo ""
echo "On your laptop:"
echo "  1. Open RViz (Fixed Frame = map)"
echo "  2. Add: Map(/map), LaserScan(/scan), TF"
echo "  3. Watch the map build as the robot wanders"
echo ""
echo "If the robot goes the wrong direction, flip front_center_deg:"
echo "  front_center_deg=0   → LiDAR faces forward"
echo "  front_center_deg=180 → LiDAR faces backward"
echo ""
echo "When done mapping, save the map (run in another terminal):"
echo "  ros2 run nav2_map_server map_saver_cli -f ${MAP_OUT}"
echo ""
echo "Emergency stop:"
echo "  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{}\""
echo ""
echo "Press CTRL+C to stop mapping."
echo "=============================================="

cleanup() {
  echo ""
  echo "Stopping mapping stack..."
  kill $WANDER_PID 2>/dev/null || true
  kill $LIDAR_PID $TF_LASER_PID $TF_LASER_FRAME_PID $MOTOR_PID $RF2O_PID $SLAM_PID 2>/dev/null || true
  kill ${BRIDGE_PID:-} ${POSE_PID:-} ${DASH_PID:-} 2>/dev/null || true
  echo "Stopped."
}

trap cleanup INT

wait

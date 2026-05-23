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

echo "Stopping old nodes..."
sudo systemctl stop thesis_robot.service 2>/dev/null || true

pkill -f sllidar || true
pkill -f rplidar || true
pkill -f amcl || true
pkill -f map_server || true
pkill -f astar_frame_navigator || true
pkill -f motor_ticks_odom || true
pkill -f motor_uart_bridge || true

sleep 2

echo "Starting final navigation stack..."

echo "1. Starting RPLIDAR A3..."
ros2 launch sllidar_ros2 sllidar_a3_launch.py \
  > $LOG_DIR/lidar.log 2>&1 &
LIDAR_PID=$!

sleep 4

echo "2. Starting static TF base_link -> LiDAR frames..."
ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser_frame \
  > $LOG_DIR/static_tf_laser_frame.log 2>&1 &
TF_LASER_FRAME_PID=$!
ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser \
  > $LOG_DIR/static_tf_laser.log 2>&1 &
TF_LASER_PID=$!

sleep 1

echo "3. Starting motor UART bridge..."
ros2 run thesis_nav motor_uart_bridge_fixed --ros-args -p port:=/dev/ttyAMA0 \
  > $LOG_DIR/motor_bridge.log 2>&1 &
MOTOR_PID=$!

sleep 2

echo "4. Starting encoder odom..."
ros2 run thesis_nav motor_ticks_odom \
  > $LOG_DIR/odom.log 2>&1 &
ODOM_PID=$!

sleep 2

echo "5. Starting map server..."
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=/home/thesis/thesis_ws/maps/rplidar_rf2o_hallway_map.yaml \
  > $LOG_DIR/map_server.log 2>&1 &
MAP_PID=$!

sleep 4

echo "Activating map server..."
ros2 lifecycle set /map_server configure || true
sleep 1
ros2 lifecycle set /map_server activate || true

sleep 2

echo "6. Starting AMCL..."
ros2 run nav2_amcl amcl --ros-args \
  -p use_sim_time:=false \
  -p base_frame_id:=base_link \
  -p odom_frame_id:=odom \
  -p global_frame_id:=map \
  -p scan_topic:=scan \
  -p laser_model_type:=likelihood_field \
  > $LOG_DIR/amcl.log 2>&1 &
AMCL_PID=$!

sleep 4

echo "Activating AMCL..."
ros2 lifecycle set /amcl configure || true
sleep 1
ros2 lifecycle set /amcl activate || true

sleep 2

echo "7. Starting A* frame-stop navigator..."
ros2 run thesis_nav astar_frame_navigator \
  > $LOG_DIR/astar_frame_navigator.log 2>&1 &
ASTAR_PID=$!

echo ""
echo "=============================================="
echo "FINAL NAVIGATION STACK STARTED"
echo "=============================================="
echo "Logs are in: $LOG_DIR"
echo ""
echo "Check topics:"
echo "  ros2 topic list"
echo "  ros2 topic hz /scan"
echo "  ros2 topic echo /astar_frame_status"
echo ""
echo "Next:"
echo "  1. Open RViz on laptop"
echo "  2. Set Fixed Frame = map"
echo "  3. Use 2D Pose Estimate at robot center"
echo "  4. Send a frame-stop route, for example:"
echo "     ros2 topic pub --once /astar_frame_goal std_msgs/msg/String \"{data: 'frame_start_to_station1'}\""
echo ""
echo "Press CTRL+C here to stop all started nodes."
echo "=============================================="

cleanup() {
  echo ""
  echo "Stopping final navigation stack..."
  timeout 1 ros2 topic pub --once --wait-matching-subscriptions 0 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" || true
  kill $LIDAR_PID $TF_LASER_FRAME_PID $TF_LASER_PID $MOTOR_PID $ODOM_PID $MAP_PID $AMCL_PID $ASTAR_PID 2>/dev/null || true
  echo "Stopped."
}

trap cleanup INT

wait

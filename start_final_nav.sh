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
pkill -f rf2o || true
pkill -f amcl || true
pkill -f map_server || true
pkill -f lifecycle_manager || true
pkill -f astar_frame_navigator || true
pkill -f motor_uart_bridge || true
pkill -f hybrid_lidar_bumper_guard || true
pkill -f static_transform_publisher || true

sleep 2

echo "Starting final navigation stack..."

echo "1. Starting RPLIDAR A3..."
ros2 launch sllidar_ros2 sllidar_a3_launch.py \
  > $LOG_DIR/lidar.log 2>&1 &
LIDAR_PID=$!

sleep 4

echo "2. Starting static TF: base_link -> laser (180 deg - LiDAR is mounted backwards)..."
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

echo "5. Starting map server..."
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=/home/thesis/thesis_ws/maps/rplidar_rf2o_hallway_map.yaml \
  > $LOG_DIR/map_server.log 2>&1 &
MAP_PID=$!

echo "Waiting for map server to be ready..."
for i in $(seq 1 15); do
  if ros2 node list 2>/dev/null | grep -q map_server; then
    echo "  map_server found."
    break
  fi
  echo "  Waiting... ($i/15)"
  sleep 1
done

echo "Activating map server..."
ros2 lifecycle set /map_server configure || true
sleep 2
ros2 lifecycle set /map_server activate || true

sleep 2

echo "6. Starting static TF: map -> odom (fixed 180 deg offset)..."
ros2 run tf2_ros static_transform_publisher 0 0 0 3.14159 0 0 map odom \
  > $LOG_DIR/static_tf_map_odom.log 2>&1 &
TF_MAP_ODOM_PID=$!

sleep 1

echo "7. Starting LiDAR bumper guard..."
# Sits between A* navigator (/cmd_vel_raw) and motor bridge (/cmd_vel).
# Stops the robot if a person or object appears in the path at runtime.
ros2 run thesis_nav hybrid_lidar_bumper_guard \
  --ros-args \
  -p robot_width:=0.40 \
  -p hallway_width:=1.5 \
  -p front_center_deg:=180.0 \
  -p front_stop_distance:=0.40 \
  -p front_slow_distance:=0.70 \
  -p side_emergency_distance:=0.12 \
  -p side_lookahead:=0.80 \
  > $LOG_DIR/bumper_guard.log 2>&1 &
BUMPER_PID=$!

sleep 1

echo "8. Starting A* frame-stop navigator (odom frame)..."
ros2 run thesis_nav astar_frame_navigator \
  --ros-args \
  -p map_frame:=odom \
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
echo "  ros2 topic echo /hybrid_bumper_debug"
echo ""
echo "Next steps:"
echo "  1. Open RViz on laptop (Fixed Frame = map)"
echo "  2. Add: Map(/map), LaserScan(/scan), Odometry(/odom_rf2o), TF"
echo "  3. Robot MUST be physically at dock_stop before sending any goal"
echo "  4. RF2O starts at (0,0) — no pose estimate needed in RViz"
echo ""
echo "Send a navigation goal:"
echo "  ros2 topic pub --once /astar_frame_goal std_msgs/msg/String \"{data: 'frame_start_to_station1'}\""
echo ""
echo "Re-record a frame stop (robot at the physical location):"
echo "  python3 tools/save_pose_once.py station1_bio_stop"
echo ""
echo "Emergency stop:"
echo "  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{}\""
echo ""
echo "Press CTRL+C here to stop all started nodes."
echo "=============================================="

cleanup() {
  echo ""
  echo "Stopping final navigation stack..."
  timeout 1 ros2 topic pub --once --wait-matching-subscriptions 0 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" || true
  kill $LIDAR_PID $TF_LASER_PID $TF_LASER_FRAME_PID $MOTOR_PID $RF2O_PID \
       $MAP_PID $TF_MAP_ODOM_PID $BUMPER_PID $ASTAR_PID 2>/dev/null || true
  echo "Stopped."
}

trap cleanup INT

wait

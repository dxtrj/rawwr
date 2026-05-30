#!/bin/bash
# =============================================================================
# RAWI — LOCALIZATION + DASHBOARD STARTUP SCRIPT
#
# Replaces start_final_nav.sh for the final demo.
#
# What this starts:
#   1.  RPLiDAR A3 driver
#   2.  Static TFs (base_link → laser / laser_frame)
#   3.  Motor UART bridge (RF2O is the odometry source — encoder odom disabled)
#   4.  Actuator UART bridge
#   5.  RF2O laser odometry  (odom → base_link TF)
#   6.  SLAM Toolbox localization  (map → odom TF, loads saved pose graph)
#   7.  rosbridge WebSocket server  (port 9090, used by the web dashboard)
#   8.  pose_broadcaster.py  (publishes /robot_pose for the dashboard)
#   9.  station_markers.py   (publishes station markers for RViz / dashboard)
#   10. goal_nav_server.py   (subscribes to /goal_pose, drives the robot)
#   11. HTTP server for the web dashboard  (port 8080)
#
# PREREQUISITE — save the SLAM pose graph after mapping:
#   ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
#     "{name: {data: '/home/thesis/thesis_ws/maps/school_map_backup'}}"
#   This creates school_map_backup.posegraph alongside the .pgm/.yaml files.
#   Without it, SLAM Toolbox localization cannot start.
#
# Usage:
#   bash start_localization.sh
#
# Access the dashboard from any device on the same network:
#   http://<pi-ip>:8080
# =============================================================================

set -e

WS=/home/thesis/thesis_ws
SCRIPTS=/home/raspi/rbot/RAWI-

# Map to localize against (can be overridden by env var or arg)
MAP_NAME="${LOCALIZATION_MAP:-${1:-school_map_backup}}"

source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

export ROS_DOMAIN_ID=7
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY

LOG=$WS/logs
mkdir -p $LOG

# ── Pose graph check ───────────────────────────────────────────────────────
POSEGRAPH=$WS/maps/$MAP_NAME.posegraph
HAVE_POSEGRAPH=1
if [ ! -f "$POSEGRAPH" ]; then
  HAVE_POSEGRAPH=0
  echo ""
  echo "WARNING: Pose graph not found: $POSEGRAPH"
  echo "  Falling back to mapping mode (robot starts at origin, builds new map)."
  echo "  To enable full localization: start mapping, drive the area, save the map."
  echo ""
fi

# ── Kill any leftover nodes ─────────────────────────────────────────────────
echo "Stopping old nodes..."
sudo systemctl stop thesis_robot.service 2>/dev/null || true
pkill -f rplidar_node          || true
pkill -f rf2o_laser_odometry   || true
pkill -f slam_toolbox          || true
pkill -f amcl                  || true
pkill -f map_server            || true
pkill -f lifecycle_manager     || true
pkill -f motor_uart_bridge     || true
pkill -f actuator_uart_bridge  || true
# goal_nav_server + apriltag_detector are systemd services now — don't pkill them.
pkill -f station_markers       || true
pkill -f astar_frame_navigator || true
pkill -f static_transform_publisher || true
# When MANAGED=1 (called from dashboard_server), keep rosbridge + pose_broadcaster
if [ "${MANAGED:-0}" = "0" ]; then
  pkill -f rosbridge           || true
  pkill -f pose_broadcaster    || true
  pkill -f dashboard_server    || true
  pkill -f "http.server"       || true
fi

sleep 2

echo ""
echo "Starting localization + dashboard stack..."

# ── 1. LiDAR ────────────────────────────────────────────────────────────────
echo "  1. RPLIDAR A3..."
ros2 launch rplidar_ros rplidar_a3_launch.py serial_port:=/dev/rplidar \
  > $LOG/lidar.log 2>&1 &
LIDAR_PID=$!
sleep 4

# ── 2. Static TFs ───────────────────────────────────────────────────────────
echo "  2. Static TFs..."
ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser \
  > $LOG/tf_laser.log 2>&1 &
TF1_PID=$!

ros2 run tf2_ros static_transform_publisher 0 0 0.02 0 0 0 base_link laser_frame \
  > $LOG/tf_laser_frame.log 2>&1 &
TF2_PID=$!
sleep 1

# ── 3. Motor UART bridge ────────────────────────────────────────────────────
echo "  3. Motor UART bridge..."
# Encoder-based odom publishing is already disabled (commented out) in
# motor_uart_bridge_fixed.py — RF2O is the sole odom source, no conflict.
ros2 run thesis_nav motor_uart_bridge_fixed \
  --ros-args -p port:=/dev/ttyAMA0 \
  > $LOG/motor_bridge.log 2>&1 &
MOTOR_PID=$!
sleep 2

# ── 4. Actuator UART bridge ─────────────────────────────────────────────────
echo "  4. Actuator UART bridge..."
ros2 run thesis_nav actuator_uart_bridge_fixed \
  --ros-args -p port:=/dev/ttyAMA10 \
  > $LOG/actuator_bridge.log 2>&1 &
ACTUATOR_PID=$!
sleep 2

# ── 5. RF2O laser odometry ──────────────────────────────────────────────────
echo "  5. RF2O laser odometry..."
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  > $LOG/rf2o.log 2>&1 &
RF2O_PID=$!
sleep 3

# ── 6. SLAM Toolbox ─────────────────────────────────────────────────────────
SLAM_LOC_PARAMS_TEMP=$(mktemp /tmp/slam_loc_XXXXX.yaml)
if [ "$HAVE_POSEGRAPH" = "1" ]; then
  echo "  6. SLAM Toolbox (localization mode) — map: $MAP_NAME..."
  sed "s|map_file_name:.*|map_file_name: $WS/maps/$MAP_NAME|" \
      $SCRIPTS/config/slam_localization_params.yaml > $SLAM_LOC_PARAMS_TEMP
  ros2 launch slam_toolbox localization_launch.py \
    slam_params_file:=$SLAM_LOC_PARAMS_TEMP \
    > $LOG/slam_localization.log 2>&1 &
else
  echo "  6. SLAM Toolbox (mapping mode — no posegraph available)..."
  ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=$SCRIPTS/config/slam_params.yaml \
    > $LOG/slam_localization.log 2>&1 &
fi
SLAM_PID=$!
sleep 5

# When MANAGED=1, rosbridge is already running — skip start
if [ "${MANAGED:-0}" = "0" ]; then
  # ── 7. rosbridge WebSocket server ─────────────────────────────────────────
  echo "  7. rosbridge WebSocket server (port 9090)..."
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    > $LOG/rosbridge.log 2>&1 &
  BRIDGE_PID=$!
  sleep 2

  # ── 8. Pose broadcaster ───────────────────────────────────────────────────
  echo "  8. Pose broadcaster (/robot_pose)..."
  python3 $SCRIPTS/pose_broadcaster.py \
    > $LOG/pose_broadcaster.log 2>&1 &
  POSE_PID=$!

  # ── 9. Dashboard server ───────────────────────────────────────────────────
  echo "  9. Dashboard management server (port 8080)..."
  ACTIVE_MAP="$MAP_NAME" python3 $SCRIPTS/dashboard_server.py \
    > $LOG/dashboard.log 2>&1 &
  DASH_PID=$!
fi

# ── AprilTag detector + Goal nav server ──────────────────────────────────────
# These now run as systemd services (rawi-apriltag, rawi-goal-nav) so they
# auto-start on boot and restart on crash — do NOT launch them here too or you
# get duplicate /cmd_vel publishers and a :8081 port clash. Just make sure
# they're up (harmless if already running).
echo "  10. AprilTag detector + Goal nav (systemd services)..."
sudo systemctl start rawi-apriltag.service rawi-goal-nav.service 2>/dev/null || true
sleep 1

# ── Print summary ────────────────────────────────────────────────────────────
PI_IP=$(hostname -I | awk '{print $1}')

echo ""
echo "============================================================"
echo "  RAWI LOCALIZATION + DASHBOARD READY"
echo "============================================================"
echo ""
echo "  Dashboard:  http://$PI_IP:8080"
echo ""
echo "  Verify stack:"
echo "    ros2 topic hz /scan"
echo "    ros2 topic echo /robot_pose"
echo "    ros2 topic echo /nav_status"
echo ""
echo "  Send a goal from CLI:"
echo "    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \\"
echo "      '{header: {frame_id: map}, pose: {position: {x: -6.22, y: 3.14}}}'"
echo ""
echo "  Emergency stop:"
echo "    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{}\""
echo ""
echo "  Logs: $LOG/"
echo ""
echo "  Press CTRL+C to stop all nodes."
echo "============================================================"

# ── Cleanup on CTRL+C ────────────────────────────────────────────────────────
cleanup() {
  echo ""
  echo "Stopping all nodes..."
  ros2 topic pub --once --wait-matching-subscriptions 0 \
    /cmd_vel geometry_msgs/msg/Twist "{}" 2>/dev/null || true
  [ -f "$SLAM_LOC_PARAMS_TEMP" ] && rm -f "$SLAM_LOC_PARAMS_TEMP"
  kill $LIDAR_PID $TF1_PID $TF2_PID $MOTOR_PID $ACTUATOR_PID \
       $RF2O_PID $SLAM_PID ${BRIDGE_PID:-} ${POSE_PID:-} \
       $GOAL_PID ${DASH_PID:-} 2>/dev/null || true
  echo "Stopped."
}

trap cleanup INT

wait

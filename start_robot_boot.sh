#!/bin/bash

# ==========================
# ROBOT AUTO-START SCRIPT
# Thesis Autonomous Waste Bin Robot
# ==========================
# This script starts the required ROS 2 nodes automatically:
# 1. LiDAR driver
# 2. Motor UART bridge
# 3. Actuator UART bridge
# 4. MQTT bridge
# 5. Main autonomy brain
#
# Notes:
# - Keep START_BRAIN=false while doing localization/mapping.
# - Change START_BRAIN=true only when ready for full autonomous behavior.
# ==========================

source /opt/ros/jazzy/setup.bash
source /home/thesis/thesis_ws/install/setup.bash

export ROS_DOMAIN_ID=7
unset ROS_LOCALHOST_ONLY

# For ROS 2 network discovery with laptop/RViz if needed
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

# ==========================
# ENABLE / DISABLE MODULES
# ==========================

START_LIDAR=true
START_MOTOR_BRIDGE=true
START_ACTUATOR_BRIDGE=true
START_MQTT_BRIDGE=true

# Keep false while doing localization.
# Set to true for final autonomous demo.
START_BRAIN=false

# Choose your main brain executable here.
# Use the one that is most stable in your package.
BRAIN_NODE="master_autonomy_raspi_corrected_v2"

# ==========================
# LOG SETUP
# ==========================

LOG_DIR=/home/thesis/thesis_ws/logs
mkdir -p $LOG_DIR

echo "======================================" >> $LOG_DIR/startup.log
echo "Robot startup started at $(date)" >> $LOG_DIR/startup.log
echo "======================================" >> $LOG_DIR/startup.log

# Stop all child processes when this script stops
trap "echo 'Stopping robot nodes at $(date)' >> $LOG_DIR/startup.log; kill 0" EXIT

# ==========================
# 1. LiDAR Driver
# ==========================

if [ "$START_LIDAR" = true ]; then
    echo "Starting LiDAR..." >> $LOG_DIR/startup.log

    ros2 launch ydlidar_ros2_driver ydlidar_launch.py \
    params_file:=/home/thesis/thesis_ws/src/ydlidar_ros2_driver/params/TminiPro.yaml \
    > $LOG_DIR/lidar.log 2>&1 &

    sleep 4
else
    echo "LiDAR disabled." >> $LOG_DIR/startup.log
fi

# ==========================
# 2. Motor UART Bridge
# ==========================

if [ "$START_MOTOR_BRIDGE" = true ]; then
    echo "Starting motor UART bridge..." >> $LOG_DIR/startup.log

    ros2 run thesis_nav motor_uart_bridge_fixed --ros-args \
    -p port:=/dev/ttyAMA0 \
    > $LOG_DIR/motor_bridge.log 2>&1 &

    sleep 3
else
    echo "Motor bridge disabled." >> $LOG_DIR/startup.log
fi

# ==========================
# 3. Actuator UART Bridge
# ==========================

if [ "$START_ACTUATOR_BRIDGE" = true ]; then
    echo "Starting actuator UART bridge..." >> $LOG_DIR/startup.log

    ros2 run thesis_nav actuator_uart_bridge_fixed --ros-args \
    -p port:=/dev/ttyAMA10 \
    > $LOG_DIR/actuator_bridge.log 2>&1 &

    sleep 3
else
    echo "Actuator bridge disabled." >> $LOG_DIR/startup.log
fi

# ==========================
# 4. MQTT Bridge
# ==========================

if [ "$START_MQTT_BRIDGE" = true ]; then
    echo "Starting MQTT bridge..." >> $LOG_DIR/startup.log

    ros2 run thesis_nav wastebin_mqtt_bridge --ros-args \
    -p 'id_map_json:="{\"0\":0,\"1\":1,\"2\":2}"' \
    > $LOG_DIR/mqtt_bridge.log 2>&1 &

    sleep 3
else
    echo "MQTT bridge disabled." >> $LOG_DIR/startup.log
fi

# ==========================
# 5. Main Robot Brain / Autonomy Node
# ==========================
# This node is responsible for the thesis objective:
# MQTT full-bin event -> navigation behavior -> AprilTag/bin handling -> actuator action.
#
# Keep START_BRAIN=false while doing localization.
# Set START_BRAIN=true for final autonomous testing.

if [ "$START_BRAIN" = true ]; then
    echo "Starting autonomy brain: $BRAIN_NODE ..." >> $LOG_DIR/startup.log

    ros2 run thesis_nav $BRAIN_NODE \
    > $LOG_DIR/brain.log 2>&1 &

    sleep 3
else
    echo "Autonomy brain disabled for localization/testing." >> $LOG_DIR/startup.log
fi

# ==========================
# STARTUP DONE
# ==========================

echo "Robot startup finished at $(date)" >> $LOG_DIR/startup.log

# Keep script alive so systemd keeps all child nodes alive
wait

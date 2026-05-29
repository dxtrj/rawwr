#!/bin/bash
# Restart only the web dashboard HTTP server (port 8080).
# Use this when you want to update the dashboard without restarting the full
# ROS stack.

SCRIPTS=/home/thesis/thesis_ws/RAWI-

pkill -f "http.server" 2>/dev/null || true
sleep 1

PI_IP=$(hostname -I | awk '{print $1}')
echo "Dashboard: http://$PI_IP:8080"

python3 -m http.server 8080 --directory $SCRIPTS/web_dashboard

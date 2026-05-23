#!/bin/bash

echo "Stopping thesis robot nodes..."

pkill -f master_autonomy_raspi_corrected_v2 || true
pkill -f wastebin_mqtt_bridge || true
pkill -f actuator_uart_bridge_fixed || true
pkill -f motor_uart_bridge_fixed || true
pkill -f ydlidar || true
pkill -f static_transform_publisher || true

echo "Stopped."

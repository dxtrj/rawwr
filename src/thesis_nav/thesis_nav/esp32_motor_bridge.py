#!/usr/bin/env python3
"""
ESP32 Motor Bridge — matches the ESP32 firmware exactly.
Subscribes to /cmd_vel (Twist), sends  VEL,x,0,w\n  over UART.
ESP32 responds: "OK CMD ...", "PONG", "OK STOP", "ESP32 MOTOR READY"
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import serial


class Esp32MotorBridge(Node):
    def __init__(self):
        super().__init__('esp32_motor_bridge')

        self.declare_parameter('port',            '/dev/ttyAMA0')
        self.declare_parameter('baudrate',        115200)
        self.declare_parameter('max_linear_cmd',  1.0)
        self.declare_parameter('max_angular_cmd', 1.0)
        # ESP32 firmware has MIN_PWM=135, so it moves on any value > 0.05.
        # Raise this only if your robot physically needs more torque to start.
        self.declare_parameter('motor_deadband',  0.60)

        self.port     = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.max_lin  = float(self.get_parameter('max_linear_cmd').value)
        self.max_ang  = float(self.get_parameter('max_angular_cmd').value)
        self.deadband = float(self.get_parameter('motor_deadband').value)

        self.lock = threading.Lock()
        self.ser  = None

        self.raw_pub    = self.create_publisher(String, '/motor_raw',    10)
        self.status_pub = self.create_publisher(String, '/motor_status', 10)

        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)

        self._connect()

        threading.Thread(target=self._read_loop, daemon=True).start()

    # ------------------------------------------------------------------
    def _connect(self):
        try:
            self.ser = serial.Serial(
                self.port, self.baudrate,
                timeout=0.1, write_timeout=1.0
            )
            self.get_logger().info(f'Opened {self.port} @ {self.baudrate} baud')
            # Give ESP32 time to boot and send its startup message
            time.sleep(1.5)
            self._send_raw('PING')
        except Exception as e:
            self.get_logger().error(f'Cannot open {self.port}: {e}')
            self.ser = None

    # ------------------------------------------------------------------
    def _apply_deadband(self, v: float) -> float:
        if abs(v) < 0.01:
            return 0.0
        if abs(v) < self.deadband:
            return math.copysign(self.deadband, v)
        return v

    # ------------------------------------------------------------------
    def _send_raw(self, line: str):
        if self.ser is None or not self.ser.is_open:
            self.get_logger().warn('Serial not open — cannot send')
            return
        try:
            with self.lock:
                self.ser.write((line.strip() + '\n').encode('utf-8'))
                self.ser.flush()
            self.get_logger().info(f'TX: {line.strip()}')
        except Exception as e:
            self.get_logger().error(f'Write failed: {e}')

    # ------------------------------------------------------------------
    def _cmd_vel_cb(self, msg: Twist):
        x = self._apply_deadband(
            max(-1.0, min(1.0, msg.linear.x / self.max_lin))
        )
        # linear.y is ignored by the ESP32 firmware
        w = self._apply_deadband(
            max(-1.0, min(1.0, msg.angular.z / self.max_ang))
        )

        if x == 0.0 and w == 0.0:
            self._send_raw('STOP')
        else:
            self._send_raw(f'VEL,{x:.3f},0.000,{w:.3f}')

    # ------------------------------------------------------------------
    def _read_loop(self):
        buf = ''
        while rclpy.ok():
            if self.ser is None or not self.ser.is_open:
                time.sleep(1.0)
                continue
            try:
                data = self.ser.read(256)
                if data:
                    buf += data.decode('utf-8', errors='ignore')
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        line = line.strip()
                        if not line:
                            continue
                        self.get_logger().info(f'RX: {line}')
                        m = String()
                        m.data = line
                        self.raw_pub.publish(m)
                        if line.startswith('OK') or line in {
                            'ESP32 MOTOR READY', 'PONG'
                        }:
                            self.status_pub.publish(m)
            except Exception as e:
                self.get_logger().error(f'Read error: {e}')
                time.sleep(0.5)

    # ------------------------------------------------------------------
    def destroy_node(self):
        self._send_raw('STOP')
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32MotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

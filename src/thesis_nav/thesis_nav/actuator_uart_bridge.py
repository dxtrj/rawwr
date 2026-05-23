#!/usr/bin/env python3

import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

try:
    import serial
    import serial.serialutil
except ImportError as exc:
    serial = None
    _SERIAL_IMPORT_ERROR = exc
else:
    _SERIAL_IMPORT_ERROR = None


class ActuatorUARTBridge(Node):
    def __init__(self):
        super().__init__('actuator_uart_bridge')

        # -----------------------------
        # Parameters
        # -----------------------------
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('read_period_sec', 0.02)
        self.declare_parameter('reconnect_period_sec', 2.0)
        self.declare_parameter('write_newline', True)
        self.declare_parameter('startup_ping', True)

        self.port: str = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate: int = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.read_period_sec: float = self.get_parameter('read_period_sec').get_parameter_value().double_value
        self.reconnect_period_sec: float = self.get_parameter('reconnect_period_sec').get_parameter_value().double_value
        self.write_newline: bool = self.get_parameter('write_newline').get_parameter_value().bool_value
        self.startup_ping: bool = self.get_parameter('startup_ping').get_parameter_value().bool_value

        # -----------------------------
        # ROS Interfaces
        # -----------------------------
        self.actuator_cmd_sub = self.create_subscription(
            String,
            '/actuator_command',
            self.actuator_command_callback,
            10
        )

        self.actuator_status_pub = self.create_publisher(
            String,
            '/actuator_status',
            10
        )

        self.actuator_raw_pub = self.create_publisher(
            String,
            '/actuator_raw_line',
            10
        )

        self.actuator_dock_state_pub = self.create_publisher(
            String,
            '/actuator_dock_state',
            10
        )

        self.frame_limit_switch_pub = self.create_publisher(
            Bool,
            '/frame_limit_switch',
            10
        )

        # -----------------------------
        # Serial state
        # -----------------------------
        self.ser: Optional['serial.Serial'] = None
        self.last_connect_attempt = 0.0
        self.did_startup_ping = False

        if serial is None:
            self.get_logger().error(
                f'pyserial is not available: {_SERIAL_IMPORT_ERROR}'
            )
        else:
            self.try_connect()

        self.read_timer = self.create_timer(self.read_period_sec, self.read_serial_loop)

        self.get_logger().info(
            f'Actuator UART bridge started | port={self.port} baudrate={self.baudrate}'
        )

    # -------------------------------------------------
    # Serial connection
    # -------------------------------------------------
    def try_connect(self):
        if serial is None:
            return

        now = time.time()
        if (now - self.last_connect_attempt) < self.reconnect_period_sec:
            return

        self.last_connect_attempt = now

        if self.ser is not None and self.ser.is_open:
            return

        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.0,
                write_timeout=1.0
            )
            self.did_startup_ping = False
            self.get_logger().info(f'Connected to actuator ESP32 on {self.port}')
        except serial.serialutil.SerialException as exc:
            self.ser = None
            self.get_logger().warning(f'Could not open {self.port}: {exc}')

    def close_serial(self):
        if self.ser is not None:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
        self.ser = None

    def ensure_connected(self):
        if self.ser is None or not self.ser.is_open:
            self.try_connect()

    # -------------------------------------------------
    # ROS command -> UART
    # -------------------------------------------------
    def actuator_command_callback(self, msg: String):
        command = msg.data.strip()
        if not command:
            return

        self.get_logger().info(f'ROS /actuator_command -> UART: {command}')
        self.send_uart_line(command)

    def send_uart_line(self, text: str):
        self.ensure_connected()

        if self.ser is None or not self.ser.is_open:
            self.get_logger().warning(
                f'Cannot send UART command, serial not connected: {text}'
            )
            return

        payload = text + ('\n' if self.write_newline else '')
        try:
            self.ser.write(payload.encode('utf-8'))
            self.ser.flush()
        except Exception as exc:
            self.get_logger().warning(f'UART write failed: {exc}')
            self.close_serial()

    # -------------------------------------------------
    # UART -> ROS
    # -------------------------------------------------
    def read_serial_loop(self):
        self.ensure_connected()

        if self.ser is None or not self.ser.is_open:
            return

        if self.startup_ping and not self.did_startup_ping:
            self.send_uart_line('PING')
            self.did_startup_ping = True

        try:
            while self.ser.in_waiting > 0:
                raw = self.ser.readline()
                if not raw:
                    break

                line = raw.decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                self.handle_uart_line(line)

        except Exception as exc:
            self.get_logger().warning(f'UART read failed: {exc}')
            self.close_serial()

    def handle_uart_line(self, line: str):
        self.get_logger().info(f'UART -> ROS raw: {line}')

        raw_msg = String()
        raw_msg.data = line
        self.actuator_raw_pub.publish(raw_msg)

        normalized = line.strip()

        # Mission-completion / brain-relevant statuses
        if normalized in {
            'pickup_done',
            'disposal_done',
            'replacement_pickup_done',
            'install_done',
            'failed',
        }:
            self.publish_text(self.actuator_status_pub, normalized)
            return

        # Optional actuator intermediate statuses
        if normalized in {
            'LOCK_DONE',
            'UNLOCK_DONE',
            'PONG',
            'ACTUATOR_READY',
        }:
            return

        # Simple dock/switch state changes from ESP32
        if normalized == 'DOCKED':
            self.publish_text(self.actuator_dock_state_pub, 'DOCKED')
            self.publish_frame_limit_switch(True)
            return

        if normalized == 'NOT_DOCKED':
            self.publish_text(self.actuator_dock_state_pub, 'NOT_DOCKED')
            self.publish_frame_limit_switch(False)
            return

        # Startup or explicit status line from ESP32:
        # STATUS,DOCKED,LOCKED
        # STATUS,NOT_DOCKED,UNLOCKED
        if normalized.startswith('STATUS,'):
            parts = [p.strip() for p in normalized.split(',')]

            if len(parts) >= 2:
                dock_state = parts[1]

                if dock_state == 'DOCKED':
                    self.publish_text(self.actuator_dock_state_pub, 'DOCKED')
                    self.publish_frame_limit_switch(True)
                elif dock_state == 'NOT_DOCKED':
                    self.publish_text(self.actuator_dock_state_pub, 'NOT_DOCKED')
                    self.publish_frame_limit_switch(False)

            return

        # If ESP32 sends an explicit serial error, normalize to failed
        if normalized.startswith('ERR'):
            self.get_logger().warning(f'ESP32 reported error: {normalized}')
            self.publish_text(self.actuator_status_pub, 'failed')
            return

    # -------------------------------------------------
    # Publishers
    # -------------------------------------------------
    def publish_text(self, publisher, text: str):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def publish_frame_limit_switch(self, value: bool):
        msg = Bool()
        msg.data = value
        self.frame_limit_switch_pub.publish(msg)

    def destroy_node(self):
        self.close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorUARTBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

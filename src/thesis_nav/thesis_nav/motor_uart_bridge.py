#!/usr/bin/env python3

import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

try:
    import serial
    import serial.serialutil
except ImportError as exc:
    serial = None
    _SERIAL_IMPORT_ERROR = exc
else:
    _SERIAL_IMPORT_ERROR = None


class MotorUARTBridge(Node):
    def __init__(self):
        super().__init__('motor_uart_bridge')

        # -----------------------------
        # Parameters
        # -----------------------------
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('read_period_sec', 0.02)
        self.declare_parameter('reconnect_period_sec', 2.0)
        self.declare_parameter('write_newline', True)
        self.declare_parameter('startup_ping', True)

        # cmd_vel scaling -> ESP32 VEL,x,y,w in range [-1, 1]
        self.declare_parameter('max_linear_x', 0.30)   # m/s equivalent scaling
        self.declare_parameter('max_linear_y', 0.30)   # strafe scaling
        self.declare_parameter('max_angular_z', 1.20)  # rad/s equivalent scaling

        # deadbands
        self.declare_parameter('linear_deadband', 0.01)
        self.declare_parameter('angular_deadband', 0.02)

        # if true, invert strafe sign before sending
        self.declare_parameter('invert_y', False)
        # if true, invert forward sign before sending
        self.declare_parameter('invert_x', False)
        # if true, invert rotation sign before sending
        self.declare_parameter('invert_w', False)

        self.port: str = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate: int = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.read_period_sec: float = self.get_parameter('read_period_sec').get_parameter_value().double_value
        self.reconnect_period_sec: float = self.get_parameter('reconnect_period_sec').get_parameter_value().double_value
        self.write_newline: bool = self.get_parameter('write_newline').get_parameter_value().bool_value
        self.startup_ping: bool = self.get_parameter('startup_ping').get_parameter_value().bool_value

        self.max_linear_x: float = self.get_parameter('max_linear_x').get_parameter_value().double_value
        self.max_linear_y: float = self.get_parameter('max_linear_y').get_parameter_value().double_value
        self.max_angular_z: float = self.get_parameter('max_angular_z').get_parameter_value().double_value

        self.linear_deadband: float = self.get_parameter('linear_deadband').get_parameter_value().double_value
        self.angular_deadband: float = self.get_parameter('angular_deadband').get_parameter_value().double_value

        self.invert_x: bool = self.get_parameter('invert_x').get_parameter_value().bool_value
        self.invert_y: bool = self.get_parameter('invert_y').get_parameter_value().bool_value
        self.invert_w: bool = self.get_parameter('invert_w').get_parameter_value().bool_value

        # -----------------------------
        # ROS Interfaces
        # -----------------------------
        self.cmd_sub = self.create_subscription(
            TwistStamped,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.raw_pub = self.create_publisher(
            String,
            '/motor_raw_line',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/motor_status',
            10
        )

        self.ticks_pub = self.create_publisher(
            String,
            '/motor_ticks',
            10
        )

        # Optional direct command topic for manual motor commands
        self.manual_cmd_sub = self.create_subscription(
            String,
            '/motor_uart_command',
            self.manual_uart_command_callback,
            10
        )

        # -----------------------------
        # Serial state
        # -----------------------------
        self.ser: Optional['serial.Serial'] = None
        self.last_connect_attempt = 0.0
        self.did_startup_ping = False

        self.last_sent_command: Optional[str] = None
        self.last_sent_time = 0.0

        if serial is None:
            self.get_logger().error(f'pyserial is not available: {_SERIAL_IMPORT_ERROR}')
        else:
            self.try_connect()

        self.read_timer = self.create_timer(self.read_period_sec, self.read_serial_loop)

        self.get_logger().info(
            f'Motor UART bridge started | port={self.port} baudrate={self.baudrate}'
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
            self.get_logger().info(f'Connected to motor ESP32 on {self.port}')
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
    # Helpers
    # -------------------------------------------------
    @staticmethod
    def clamp(v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def normalize_cmd_vel(self, x_mps: float, y_mps: float, w_rps: float):
        if abs(x_mps) < self.linear_deadband:
            x_mps = 0.0
        if abs(y_mps) < self.linear_deadband:
            y_mps = 0.0
        if abs(w_rps) < self.angular_deadband:
            w_rps = 0.0

        x = x_mps / self.max_linear_x if self.max_linear_x > 0 else 0.0
        y = y_mps / self.max_linear_y if self.max_linear_y > 0 else 0.0
        w = w_rps / self.max_angular_z if self.max_angular_z > 0 else 0.0

        x = self.clamp(x, -1.0, 1.0)
        y = self.clamp(y, -1.0, 1.0)
        w = self.clamp(w, -1.0, 1.0)

        if self.invert_x:
            x = -x
        if self.invert_y:
            y = -y
        if self.invert_w:
            w = -w

        return x, y, w

    def send_uart_line(self, text: str):
        self.ensure_connected()

        if self.ser is None or not self.ser.is_open:
            self.get_logger().warning(f'Cannot send UART command, serial not connected: {text}')
            return

        payload = text + ('\n' if self.write_newline else '')
        try:
            self.ser.write(payload.encode('utf-8'))
            self.ser.flush()
            self.last_sent_command = text
            self.last_sent_time = time.time()
        except Exception as exc:
            self.get_logger().warning(f'UART write failed: {exc}')
            self.close_serial()

    # -------------------------------------------------
    # ROS -> UART
    # -------------------------------------------------
    def cmd_vel_callback(self, msg: TwistStamped):
        x_mps = float(msg.twist.linear.x)
        y_mps = float(msg.twist.linear.y)
        w_rps = float(msg.twist.angular.z)

        x, y, w = self.normalize_cmd_vel(x_mps, y_mps, w_rps)

        if x == 0.0 and y == 0.0 and w == 0.0:
            command = 'STOP'
        else:
            command = f'VEL,{x:.3f},{y:.3f},{w:.3f}'

        self.send_uart_line(command)

    def manual_uart_command_callback(self, msg: String):
        command = msg.data.strip()
        if not command:
            return
        self.get_logger().info(f'ROS /motor_uart_command -> UART: {command}')
        self.send_uart_line(command)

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
        self.get_logger().info(f'Motor UART raw: {line}')

        raw_msg = String()
        raw_msg.data = line
        self.raw_pub.publish(raw_msg)

        if line.startswith('STATUS,'):
            msg = String()
            msg.data = line
            self.status_pub.publish(msg)
            return

        if line.startswith('TICKS,'):
            msg = String()
            msg.data = line
            self.ticks_pub.publish(msg)
            return

        # informational lines
        if line in {'PONG', 'MOTOR_READY', 'VEL_OK', 'RAW_OK', 'STOPPED', 'TICKS_RESET', 'TIMEOUT_STOP'}:
            return

        if line.startswith('ERR'):
            self.get_logger().warning(f'Motor ESP32 reported error: {line}')
            return

    def destroy_node(self):
        try:
            self.send_uart_line('STOP')
        except Exception:
            pass
        self.close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorUARTBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

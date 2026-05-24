
#!/usr/bin/env python3

import math
import threading
import time

import rclpy
from rclpy.node import Node

import serial

from std_msgs.msg import String
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class MotorUartBridge(Node):
    def __init__(self):
        super().__init__('motor_uart_bridge')

        # UART params
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 115200)

        # Odom calibration params
        self.declare_parameter('ticks_per_rev', 1040.0)      # CHANGE later after calibration/spec
        self.declare_parameter('wheel_radius_m', 0.048)      # CHANGE to your real wheel radius
        self.declare_parameter('wheel_base_m', 0.25)         # front-back wheel distance
        self.declare_parameter('track_width_m', 0.22)        # left-right wheel distance

        # cmd_vel scaling to ESP32 normalized range -1 to 1
        self.declare_parameter('max_linear_cmd', 1.0)
        self.declare_parameter('max_angular_cmd', 1.0)
        # Minimum value the ESP32 motors respond to (deadband threshold)
        self.declare_parameter('motor_deadband', 0.60)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)

        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.wheel_radius_m = float(self.get_parameter('wheel_radius_m').value)
        self.wheel_base_m = float(self.get_parameter('wheel_base_m').value)
        self.track_width_m = float(self.get_parameter('track_width_m').value)

        self.max_linear_cmd = float(self.get_parameter('max_linear_cmd').value)
        self.max_angular_cmd = float(self.get_parameter('max_angular_cmd').value)
        self.motor_deadband = float(self.get_parameter('motor_deadband').value)

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius_m) / self.ticks_per_rev
        self.rotation_radius_m = (self.wheel_base_m + self.track_width_m) / 2.0

        self.raw_pub = self.create_publisher(String, '/motor_raw_line', 10)
        self.status_pub = self.create_publisher(String, '/motor_status', 10)
        self.ticks_pub = self.create_publisher(String, '/motor_ticks', 10)
        # self.odom_pub = self.create_publisher(Odometry, '/odom', 20)

        # self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.motor_cmd_sub = self.create_subscription(
            String,
            '/motor_uart_command',
            self.motor_uart_command_callback,
            10
        )

        self.ser = serial.Serial(
            self.port,
            self.baudrate,
            timeout=0.02,
            write_timeout=0.5
        )

        self.get_logger().info(f'Connected to motor ESP32 on {self.port}')
        self.get_logger().info(f'Baudrate: {self.baudrate}')
        self.get_logger().info('Publishing /motor_raw_line, /motor_ticks, /motor_status')
        # self.get_logger().info('Publishing real /odom and TF odom -> base_link from encoder ticks')

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_ticks = None
        self.prev_time = None

        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_wz = 0.0

        self.lock = threading.Lock()

        self.reader_thread = threading.Thread(target=self.read_loop, daemon=True)
        self.reader_thread.start()

    def clamp(self, value, lo, hi):
        return max(lo, min(hi, value))

    def apply_deadband(self, value):
        """Boost any non-zero command to at least motor_deadband so ESP32 responds."""
        if abs(value) < 0.01:
            return 0.0
        if abs(value) < self.motor_deadband:
            return math.copysign(self.motor_deadband, value)
        return value

    def send_line(self, line):
        try:
            with self.lock:
                self.ser.write((line.strip() + '\n').encode('utf-8'))
                self.ser.flush()
            self.get_logger().info(f'ROS -> motor UART: {line.strip()}')
        except Exception as e:
            self.get_logger().error(f'Failed to write to motor UART: {e}')

    def cmd_vel_callback(self, msg):
        x = self.apply_deadband(self.clamp(msg.linear.x / self.max_linear_cmd, -1.0, 1.0))
        y = self.apply_deadband(self.clamp(msg.linear.y / self.max_linear_cmd, -1.0, 1.0))
        w = self.apply_deadband(self.clamp(msg.angular.z / self.max_angular_cmd, -1.0, 1.0))

        self.last_vx = msg.linear.x
        self.last_vy = msg.linear.y
        self.last_wz = msg.angular.z

        self.send_line(f'VEL,{x:.3f},{y:.3f},{w:.3f}')

    def motor_uart_command_callback(self, msg):
        self.send_line(msg.data)

    def publish_text(self, pub, text):
        m = String()
        m.data = text
        pub.publish(m)

    def read_loop(self):
        buffer = ''

        while rclpy.ok():
            try:
                data = self.ser.read(128)

                if not data:
                    continue

                buffer += data.decode('utf-8', errors='ignore')

                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()

                    if line:
                        self.handle_uart_line(line)

            except Exception as e:
                self.get_logger().error(f'Motor UART read error: {e}')
                time.sleep(0.2)

    def handle_uart_line(self, line):
        self.get_logger().info(f'Motor UART -> ROS raw: {line}')
        self.publish_text(self.raw_pub, line)

        if line.startswith('TICKS,'):
            self.publish_text(self.ticks_pub, line)
            self.handle_ticks(line)
            return

        if line.startswith('STATUS') or line in {
            'MOTOR_READY',
            'VEL_OK',
            'STOPPED',
            'TIMEOUT_STOP',
            'TICKS_RESET',
            'PONG'
        } or line.startswith('ERR'):
            self.publish_text(self.status_pub, line)
            return

        self.publish_text(self.status_pub, line)

    def handle_ticks(self, line):
        parts = line.split(',')

        if len(parts) != 5:
            self.get_logger().warn(f'Bad TICKS format: {line}')
            return

        try:
            fl = int(parts[1])
            fr = int(parts[2])
            rl = int(parts[3])
            rr = int(parts[4])
        except ValueError:
            self.get_logger().warn(f'Cannot parse TICKS: {line}')
            return

        now = self.get_clock().now()

        if self.prev_ticks is None:
            self.prev_ticks = (fl, fr, rl, rr)
            self.prev_time = now
            # self.publish_odom(now, 0.0, 0.0, 0.0)
            return

        prev_fl, prev_fr, prev_rl, prev_rr = self.prev_ticks

        dfl_ticks = fl - prev_fl
        dfr_ticks = fr - prev_fr
        drl_ticks = rl - prev_rl
        drr_ticks = rr - prev_rr

        dt = (now - self.prev_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        self.prev_ticks = (fl, fr, rl, rr)
        self.prev_time = now

        dfl = dfl_ticks * self.meters_per_tick
        dfr = dfr_ticks * self.meters_per_tick
        drl = drl_ticks * self.meters_per_tick
        drr = drr_ticks * self.meters_per_tick

        # Mecanum inverse kinematics, consistent with ESP32:
        # FL = x + y + w
        # FR = x - y - w
        # RL = x - y + w
        # RR = x + y - w
        dx_robot = (dfl + dfr + drl + drr) / 4.0
        dy_robot = (dfl - dfr - drl + drr) / 4.0

        if abs(self.rotation_radius_m) < 1e-6:
            dtheta = 0.0
        else:
            dtheta = (dfl - dfr + drl - drr) / (4.0 * self.rotation_radius_m)

        # Convert robot-frame movement to odom/world frame
        mid_theta = self.theta + (dtheta / 2.0)

        dx_world = dx_robot * math.cos(mid_theta) - dy_robot * math.sin(mid_theta)
        dy_world = dx_robot * math.sin(mid_theta) + dy_robot * math.cos(mid_theta)

        self.x += dx_world
        self.y += dy_world
        self.theta += dtheta

        # Keep theta inside -pi to pi
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        vx = dx_robot / dt
        vy = dy_robot / dt
        wz = dtheta / dt

        # self.publish_odom(now, vx, vy, wz)

    def publish_odom(self, now, vx, vy, wz):
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

        # Odometry message
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        # Rough covariance values
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.10

        odom.twist.covariance[0] = 0.10
        odom.twist.covariance[7] = 0.10
        odom.twist.covariance[35] = 0.20

        self.odom_pub.publish(odom)

    def destroy_node(self):
        try:
            self.send_line('STOP')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorUartBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

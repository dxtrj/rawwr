#!/usr/bin/env python3

import json
import os
import threading
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
from sensor_msgs.msg import BatteryState

try:
    import paho.mqtt.client as mqtt
except ImportError as exc:
    mqtt = None
    _MQTT_IMPORT_ERROR = exc
else:
    _MQTT_IMPORT_ERROR = None


DEFAULT_ID_MAP = {
    "01": 0,
    "02": 1,
    "03": 2,
    "04": 3,
}


class WasteBinMqttBridge(Node):
    """
    ROS2 <-> MQTT bridge for the WasteBin system.

    Main jobs:
    1) Subscribe to WasteBin/Robot/Collect and convert wastebin_id -> /bin_full_event (Int32)
    2) Publish robot activity to WasteBin/Robot/Status
    3) Publish robot battery to WasteBin/Robot/Battery

    Note:
    - This node handles Raspberry Pi <-> MQTT broker communication.
    - ESP32 communication is still handled by the UART bridge nodes.
    """

    def __init__(self):
        super().__init__('wastebin_mqtt_bridge')

        # MQTT connection parameters
        self.declare_parameter('broker_host', os.getenv('WASTEBIN_MQTT_HOST', '13.214.212.87'))
        self.declare_parameter('broker_port', int(os.getenv('WASTEBIN_MQTT_PORT', '1883')))
        self.declare_parameter('username', os.getenv('WASTEBIN_MQTT_USERNAME', 'mqtt'))
        self.declare_parameter('password', os.getenv('WASTEBIN_MQTT_PASSWORD', 'ICPHmqtt!'))
        self.declare_parameter('client_id', f'wastebin_ros2_bridge_{int(time.time())}')
        self.declare_parameter('keepalive_sec', 30)
        self.declare_parameter('reconnect_period_sec', 3.0)

        # MQTT topics from the supplied API sheet
        self.declare_parameter('mqtt_collect_topic', 'WasteBin/Robot/Collect')
        self.declare_parameter('mqtt_status_topic', 'WasteBin/Robot/Status')
        self.declare_parameter('mqtt_battery_topic', 'WasteBin/Robot/Battery')

        # ROS topics
        self.declare_parameter('ros_bin_full_topic', '/bin_full_event')
        self.declare_parameter('ros_navigation_goal_topic', '/navigation_goal')
        self.declare_parameter('ros_actuator_command_topic', '/actuator_command')
        self.declare_parameter('ros_battery_topic', '/battery_state')

        # Behaviour
        self.declare_parameter('status_publish_period_sec', 2.0)
        self.declare_parameter('battery_publish_period_sec', 10.0)
        self.declare_parameter('default_battery_percent', 90.0)
        self.declare_parameter('id_map_json', json.dumps(DEFAULT_ID_MAP))

        self.broker_host = self.get_parameter('broker_host').value
        self.broker_port = int(self.get_parameter('broker_port').value)
        self.username = self.get_parameter('username').value
        self.password = self.get_parameter('password').value
        self.client_id = self.get_parameter('client_id').value
        self.keepalive_sec = int(self.get_parameter('keepalive_sec').value)
        self.reconnect_period_sec = float(self.get_parameter('reconnect_period_sec').value)

        self.mqtt_collect_topic = self.get_parameter('mqtt_collect_topic').value
        self.mqtt_status_topic = self.get_parameter('mqtt_status_topic').value
        self.mqtt_battery_topic = self.get_parameter('mqtt_battery_topic').value

        self.ros_bin_full_topic = self.get_parameter('ros_bin_full_topic').value
        self.ros_navigation_goal_topic = self.get_parameter('ros_navigation_goal_topic').value
        self.ros_actuator_command_topic = self.get_parameter('ros_actuator_command_topic').value
        self.ros_battery_topic = self.get_parameter('ros_battery_topic').value

        self.status_publish_period_sec = float(self.get_parameter('status_publish_period_sec').value)
        self.battery_publish_period_sec = float(self.get_parameter('battery_publish_period_sec').value)
        self.default_battery_percent = float(self.get_parameter('default_battery_percent').value)

        raw_id_map = self.get_parameter('id_map_json').value
        self.id_map = self._parse_id_map(raw_id_map)

        self.bin_full_pub = self.create_publisher(Int32, self.ros_bin_full_topic, 10)

        self.bin_full_sub = self.create_subscription(
            Int32, self.ros_bin_full_topic, self.bin_full_callback, 10
        )
        self.nav_goal_sub = self.create_subscription(
            String, self.ros_navigation_goal_topic, self.navigation_goal_callback, 10
        )
        self.actuator_command_sub = self.create_subscription(
            String, self.ros_actuator_command_topic, self.actuator_command_callback, 10
        )
        self.battery_sub = self.create_subscription(
            BatteryState, self.ros_battery_topic, self.battery_callback, 10
        )

        self.current_activity = 'IDLE'
        self.last_activity_sent: Optional[str] = None
        self.last_battery_percent = self.default_battery_percent
        self.last_collect_id: Optional[str] = None
        self.last_collect_stamp = 0.0
        self.collect_dedupe_sec = 2.0

        self.mqtt_client = None
        self.mqtt_connected = False
        self.last_connect_attempt = 0.0
        self.mqtt_lock = threading.Lock()

        if mqtt is None:
            self.get_logger().error(f'paho-mqtt is not available: {_MQTT_IMPORT_ERROR}')
        else:
            self._setup_mqtt_client()
            self._try_connect_mqtt()

        self.status_timer = self.create_timer(self.status_publish_period_sec, self.publish_status_heartbeat)
        self.battery_timer = self.create_timer(self.battery_publish_period_sec, self.publish_battery_heartbeat)
        self.reconnect_timer = self.create_timer(1.0, self._try_connect_mqtt)

        self.get_logger().info(
            f'WasteBin MQTT bridge started | broker={self.broker_host}:{self.broker_port} '
            f'collect_topic={self.mqtt_collect_topic}'
        )
        self.get_logger().info(f'Using wastebin_id -> station mapping: {self.id_map}')

    # ---------------- MQTT setup ----------------
    def _setup_mqtt_client(self):
        self.mqtt_client = mqtt.Client(client_id=self.client_id, clean_session=True)
        self.mqtt_client.username_pw_set(self.username, self.password)
        self.mqtt_client.on_connect = self._on_mqtt_connect
        self.mqtt_client.on_disconnect = self._on_mqtt_disconnect
        self.mqtt_client.on_message = self._on_mqtt_message

    def _try_connect_mqtt(self):
        if mqtt is None or self.mqtt_client is None:
            return
        if self.mqtt_connected:
            return

        now = time.time()
        if (now - self.last_connect_attempt) < self.reconnect_period_sec:
            return

        self.last_connect_attempt = now

        try:
            self.get_logger().info('Connecting to WasteBin MQTT broker...')
            self.mqtt_client.connect(self.broker_host, self.broker_port, self.keepalive_sec)
            self.mqtt_client.loop_start()
        except Exception as exc:
            self.mqtt_connected = False
            self.get_logger().warning(f'MQTT connection failed: {exc}')

    def _on_mqtt_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.mqtt_connected = True
            self.get_logger().info('Connected to WasteBin MQTT broker.')
            client.subscribe(self.mqtt_collect_topic)
            self.get_logger().info(f'Subscribed to MQTT topic: {self.mqtt_collect_topic}')
            self.publish_status_heartbeat(force=True)
            self.publish_battery_heartbeat(force=True)
        else:
            self.mqtt_connected = False
            self.get_logger().warning(f'MQTT connect returned non-zero rc={rc}')

    def _on_mqtt_disconnect(self, client, userdata, rc):
        self.mqtt_connected = False
        self.get_logger().warning(f'MQTT disconnected rc={rc}')

    def _on_mqtt_message(self, client, userdata, msg):
        topic = msg.topic
        payload = msg.payload.decode('utf-8', errors='ignore').strip()
        self.get_logger().info(f'MQTT RX [{topic}] {payload}')

        if topic == self.mqtt_collect_topic:
            self.handle_collect_message(payload)

    # ---------------- Parsing / mapping ----------------
    def _parse_id_map(self, text: str) -> Dict[str, int]:
        try:
            parsed = json.loads(text)
            return {str(k): int(v) for k, v in parsed.items()}
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse id_map_json={text!r}: {exc}. Falling back to defaults.'
            )
            return dict(DEFAULT_ID_MAP)

    def handle_collect_message(self, payload: str):
        try:
            data = json.loads(payload)
        except json.JSONDecodeError as exc:
            self.get_logger().warning(f'Invalid JSON on collect topic: {exc}')
            return

        wastebin_id = str(data.get('wastebin_id', '')).strip()
        if not wastebin_id:
            self.get_logger().warning('Collect message missing wastebin_id.')
            return

        station_tag = self.id_map.get(wastebin_id)
        if station_tag is None:
            self.get_logger().warning(
                f'No mapping found for wastebin_id={wastebin_id}. Update id_map_json.'
            )
            return

        now = time.time()
        if self.last_collect_id == wastebin_id and (now - self.last_collect_stamp) < self.collect_dedupe_sec:
            self.get_logger().info(f'Ignoring duplicate collect command for wastebin_id={wastebin_id}')
            return

        ros_msg = Int32()
        ros_msg.data = station_tag
        self.bin_full_pub.publish(ros_msg)

        self.last_collect_id = wastebin_id
        self.last_collect_stamp = now

        self.get_logger().info(
            f'MQTT collect command translated: wastebin_id={wastebin_id} -> station_tag={station_tag}'
        )
        self.set_activity('COLLECTING')

    # ---------------- ROS callbacks ----------------
    def bin_full_callback(self, msg: Int32):
        # Local mission start also counts as collecting.
        if int(msg.data) in (0, 1, 2, 3):
            self.set_activity('COLLECTING')

    def navigation_goal_callback(self, msg: String):
        goal = msg.data.strip().lower()
        if not goal:
            return

        if 'disposal' in goal:
            self.set_activity('DISPOSING')
        elif goal == 'dock' or 'dock' in goal:
            self.set_activity('HOMING')
        else:
            self.set_activity('COLLECTING')

    def actuator_command_callback(self, msg: String):
        command = msg.data.strip().lower()
        if not command:
            return

        if 'drop_bin_at_disposal' in command:
            self.set_activity('DISPOSING')
        elif 'pickup' in command or 'install' in command:
            self.set_activity('COLLECTING')

    def battery_callback(self, msg: BatteryState):
        percent: Optional[float] = None

        if msg.percentage is not None and msg.percentage == msg.percentage:  # not NaN
            if 0.0 <= msg.percentage <= 1.0:
                percent = msg.percentage * 100.0
            elif 0.0 <= msg.percentage <= 100.0:
                percent = msg.percentage

        if percent is not None:
            self.last_battery_percent = max(0.0, min(100.0, percent))
            if self.last_battery_percent <= 20.0:
                self.set_activity('CHARGING')

    # ---------------- MQTT publishers ----------------
    def set_activity(self, activity: str):
        normalized = activity.strip().upper()
        if normalized not in {'IDLE', 'COLLECTING', 'DISPOSING', 'CHARGING', 'HOMING'}:
            self.get_logger().warning(f'Ignoring invalid activity={activity}')
            return
        self.current_activity = normalized

    def publish_status_heartbeat(self, force: bool = False):
        if not self.mqtt_connected or self.mqtt_client is None:
            return

        payload = json.dumps({'activity': self.current_activity})

        # Publish every timer tick because the API sheet says the server triggers
        # collection whenever Robot/Status is received.
        if force or self.current_activity != self.last_activity_sent or True:
            self._mqtt_publish(self.mqtt_status_topic, payload)
            self.last_activity_sent = self.current_activity

    def publish_battery_heartbeat(self, force: bool = False):
        if not self.mqtt_connected or self.mqtt_client is None:
            return

        battery_text = str(int(round(self.last_battery_percent)))
        payload = json.dumps({'battery': battery_text})
        self._mqtt_publish(self.mqtt_battery_topic, payload)

    def _mqtt_publish(self, topic: str, payload: str):
        with self.mqtt_lock:
            try:
                info = self.mqtt_client.publish(topic, payload)
                if info.rc != mqtt.MQTT_ERR_SUCCESS:
                    self.get_logger().warning(
                        f'MQTT publish returned rc={info.rc} topic={topic} payload={payload}'
                    )
                else:
                    self.get_logger().info(f'MQTT TX [{topic}] {payload}')
            except Exception as exc:
                self.mqtt_connected = False
                self.get_logger().warning(f'MQTT publish failed: {exc}')

    def destroy_node(self):
        try:
            self.set_activity('IDLE')
            self.publish_status_heartbeat(force=True)
        except Exception:
            pass

        try:
            if self.mqtt_client is not None:
                self.mqtt_client.loop_stop()
                self.mqtt_client.disconnect()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WasteBinMqttBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

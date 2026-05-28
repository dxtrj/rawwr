#!/usr/bin/env python3
"""
Robot Navigation Web GUI
Accessible from any device on the same WiFi: http://192.168.8.106:5000
"""

import math
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import yaml
from flask import Flask, jsonify, render_template_string
import tf2_ros

# ── Paths ──────────────────────────────────────────────────────────────────

STOPS_FILE = Path('/home/thesis/thesis_ws/src/thesis_nav/thesis_nav/frame_stops.yaml')

HIDDEN_PREFIXES = ('wp_',)

def load_stops():
    if not STOPS_FILE.exists():
        return {}
    data = yaml.safe_load(STOPS_FILE.read_text()) or {}
    return {k: v for k, v in data.items() if not any(k.startswith(p) for p in HIDDEN_PREFIXES)}

# ── ROS2 Node ──────────────────────────────────────────────────────────────

class RobotInterface(Node):
    def __init__(self):
        super().__init__('robot_gui')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.status   = 'IDLE'
        self.target_x = None
        self.target_y = None
        self.target_yaw = None
        self.navigating = False
        self.distance = 0.0

        self.create_subscription(
            LaserScan, '/scan', self._scan_cb,
            rclpy.qos.QoSProfile(depth=10,
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT))

        self.obstacle_ahead = False
        self.create_timer(0.1, self._control_loop)
        self.get_logger().info('Robot GUI node started')

    def _scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        front = list(range(n//2 - n//12, n//2 + n//12))
        ranges = [msg.ranges[i] for i in front
                  if msg.range_min < msg.ranges[i] < msg.range_max]
        self.obstacle_ahead = bool(ranges) and min(ranges) < 0.35

    def _get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            return x, y, yaw
        except:
            return None

    def _control_loop(self):
        if not self.navigating:
            return

        pose = self._get_pose()
        if pose is None:
            self.status = 'Waiting for odom...'
            return

        x, y, yaw = pose
        dx = self.target_x - x
        dy = self.target_y - y
        self.distance = math.hypot(dx, dy)

        self.status = f'Navigating... {self.distance:.2f}m remaining'

        if self.distance < 0.25:
            if self.target_yaw is not None:
                yaw_err = math.atan2(math.sin(self.target_yaw - yaw),
                                     math.cos(self.target_yaw - yaw))
                if abs(yaw_err) > 0.1:
                    cmd = Twist()
                    cmd.angular.z = max(-1.0, min(1.0, 1.5 * yaw_err))
                    self.cmd_pub.publish(cmd)
                    return
            self.cmd_pub.publish(Twist())
            self.navigating = False
            self.status = 'REACHED destination!'
            self.get_logger().info('Reached destination')
            return

        cmd = Twist()
        if self.obstacle_ahead:
            self.status = 'Obstacle ahead — waiting...'
        else:
            heading = math.atan2(dy, dx)
            heading_err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
            cmd.linear.x  = 0.66
            cmd.angular.z = max(-1.0, min(1.0, 1.5 * heading_err))
        self.cmd_pub.publish(cmd)

    def navigate_to(self, stop_name):
        stops = load_stops()
        if stop_name not in stops:
            self.status = f'Unknown stop: {stop_name}'
            return False
        s = stops[stop_name]
        self.target_x   = float(s['x'])
        self.target_y   = float(s['y'])
        self.target_yaw = math.radians(float(s['yaw_deg'])) if 'yaw_deg' in s else None
        self.navigating = True
        self.status = f'Going to {stop_name}...'
        self.get_logger().info(f'Navigating to {stop_name} ({self.target_x:.2f}, {self.target_y:.2f})')
        return True

    def emergency_stop(self):
        self.navigating = False
        self.cmd_pub.publish(Twist())
        self.status = 'EMERGENCY STOP'

# ── HTML ───────────────────────────────────────────────────────────────────

HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Robot Control</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: 'Segoe UI', Arial, sans-serif;
    background: #0d1117; color: #e6edf3;
    padding: 16px; max-width: 480px; margin: 0 auto;
  }
  header { text-align: center; margin-bottom: 20px; padding-bottom: 12px; border-bottom: 1px solid #21262d; }
  header h1 { font-size: 1.4em; color: #58a6ff; }
  header p  { font-size: 0.78em; color: #8b949e; margin-top: 4px; }

  .status-card {
    background: #161b22; border: 1px solid #21262d;
    border-radius: 10px; padding: 14px; margin-bottom: 18px; text-align: center;
  }
  .status-label { font-size: 0.75em; color: #8b949e; text-transform: uppercase; letter-spacing: 1px; }
  .status-value {
    margin-top: 6px; font-size: 0.95em; font-weight: bold;
    padding: 6px 14px; border-radius: 20px; display: inline-block;
    background: #21262d; color: #58a6ff; word-break: break-all;
  }
  .status-value.moving  { background: #1f6feb; color: #fff; }
  .status-value.reached { background: #238636; color: #fff; }
  .status-value.stopped { background: #da3633; color: #fff; }

  section { margin-bottom: 20px; }
  section h2 { font-size: 0.78em; color: #8b949e; text-transform: uppercase; letter-spacing: 1px; margin-bottom: 10px; }
  .btn-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .btn { padding: 16px 10px; border: none; border-radius: 8px; font-size: 0.88em; font-weight: 600; cursor: pointer; }
  .btn:active { opacity: 0.7; }
  .btn-stop { background: #1f6feb; color: #fff; }

  .estop {
    width: 100%; padding: 18px; background: #da3633; color: #fff;
    font-size: 1.1em; font-weight: 700; border: none; border-radius: 10px;
    cursor: pointer; margin-top: 4px;
  }
  .estop:active { background: #b91c1c; }
  .toast {
    position: fixed; bottom: 24px; left: 50%; transform: translateX(-50%);
    background: #30363d; color: #e6edf3; padding: 10px 22px;
    border-radius: 20px; font-size: 0.85em; display: none; z-index: 999;
  }
</style>
</head>
<body>
<header>
  <h1>🤖 Robot Navigation</h1>
  <p>Waste Collection System — Thesis Demo</p>
</header>

<div class="status-card">
  <div class="status-label">Navigation Status</div>
  <div class="status-value" id="status-text">Connecting...</div>
</div>

<section>
  <h2>Go to Stop</h2>
  <div class="btn-grid" id="stops-grid"></div>
</section>

<button class="estop" onclick="estop()">⛔ EMERGENCY STOP</button>
<div class="toast" id="toast"></div>

<script>
const stops = {{ stops|tojson }};

function label(s) {
  return s.replace(/_/g, ' ').replace(/\b\w/g, c => c.toUpperCase());
}

stops.forEach(s => {
  const btn = document.createElement('button');
  btn.className = 'btn btn-stop';
  btn.textContent = label(s);
  btn.onclick = () => goTo(s);
  document.getElementById('stops-grid').appendChild(btn);
});

function goTo(stop) {
  fetch('/goto/' + encodeURIComponent(stop))
    .then(r => r.json())
    .then(() => toast('Going to: ' + label(stop)));
}

function estop() {
  fetch('/estop').then(r => r.json()).then(() => toast('EMERGENCY STOP'));
}

function toast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg; el.style.display = 'block';
  setTimeout(() => el.style.display = 'none', 2500);
}

function updateStatus() {
  fetch('/status').then(r => r.json()).then(d => {
    const el = document.getElementById('status-text');
    el.textContent = d.status;
    el.className = 'status-value';
    const s = d.status.toLowerCase();
    if (s.includes('navigating') || s.includes('going'))  el.classList.add('moving');
    else if (s.includes('reached'))                        el.classList.add('reached');
    else if (s.includes('stop') || s.includes('obstacle')) el.classList.add('stopped');
  }).catch(() => {});
}
setInterval(updateStatus, 800);
updateStatus();
</script>
</body>
</html>
"""

# ── Flask ──────────────────────────────────────────────────────────────────

app = Flask(__name__)
robot: RobotInterface = None


@app.route('/')
def index():
    return render_template_string(HTML, stops=list(load_stops().keys()))


@app.route('/goto/<stop>')
def goto(stop):
    ok = robot.navigate_to(stop)
    return jsonify({'status': 'navigating' if ok else 'error', 'stop': stop})


@app.route('/estop')
def estop():
    robot.emergency_stop()
    return jsonify({'status': 'stopped'})


@app.route('/status')
def status():
    return jsonify({'status': robot.status, 'distance': robot.distance})


# ── Main ───────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    rclpy.init()
    robot = RobotInterface()

    spin_thread = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    spin_thread.start()

    pi_ip = '192.168.8.106'
    print()
    print('=' * 48)
    print('  Robot Navigation GUI')
    print(f'  Open on ANY device:  http://{pi_ip}:5000')
    print('=' * 48)
    print()

    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

#!/usr/bin/env python3
"""
RAWI AprilTag detector + calibration server.

Captures from the robot's centre camera, detects tag36h11 AprilTags, and
publishes everything the docking flow and the web dashboard need:

  /apriltag/seen      Bool     - a tag is currently visible
  /apriltag/id        Int32    - id of the nearest tag
  /apriltag/distance  Float32  - estimated Z distance (m) from pose (needs fx)
  /apriltag/center_x  Float32  - tag centre x in pixels
  /apriltag/size_px   Float32  - tag apparent size in px (mean edge length)
  /apriltag/info      String   - JSON with all of the above + image w/h, err_px

Live calibration (no restart) via /apriltag/params (std_msgs/String),
comma-separated "key=value":
  tag_size, fx, fy, cx, cy, detect_rate          - applied live
  camera_index, width, height, family            - applied on camera reopen

A built-in MJPEG server streams the annotated frame (tag outline, centre line,
id, distance, size) at  http://<pi>:8081/stream.mjpg  for visual calibration.

Everything that used to be hard-coded is now a parameter so it can be tuned
entirely from the dashboard.
"""

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32, Bool, String
from pyapriltags import Detector

MJPEG_PORT = 8081


class AprilTagDetector(Node):
    def __init__(self):
        super().__init__('apriltag_detector')

        # ── Parameters (all live-tunable from the dashboard) ──────────────────
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('width',  640)        # original 4:3 framing (no crop)
        self.declare_parameter('height', 480)
        self.declare_parameter('family', 'tag36h11')
        self.declare_parameter('tag_size', 0.10)     # metres (physical tag edge)
        self.declare_parameter('detect_rate', 10.0)  # Hz
        self.declare_parameter('quad_decimate', 1.0) # 1.0 = no downsample (best detection)
        self.declare_parameter('quad_sigma', 0.0)    # gaussian blur to help noisy frames
        # Detection LATCH: after a successful detection, keep reporting that tag
        # (held) for this many seconds across dropped/flickering frames so the
        # robot adjusts from the last good value instead of going to "searching".
        self.declare_parameter('detect_hold', 0.8)   # seconds
        # Intrinsics — defaults are rough; calibrate fx for accurate distance.
        self.declare_parameter('fx', 0.0)            # 0 → auto (0.9*width)
        self.declare_parameter('fy', 0.0)
        self.declare_parameter('cx', 0.0)            # 0 → auto (width/2)
        self.declare_parameter('cy', 0.0)

        self.camera_index = int(self.get_parameter('camera_index').value)
        self.width        = int(self.get_parameter('width').value)
        self.height       = int(self.get_parameter('height').value)
        self.family       = str(self.get_parameter('family').value)
        self.tag_size     = float(self.get_parameter('tag_size').value)
        self.detect_rate  = float(self.get_parameter('detect_rate').value)
        self.quad_decimate = float(self.get_parameter('quad_decimate').value)
        self.quad_sigma    = float(self.get_parameter('quad_sigma').value)
        self.detect_hold   = float(self.get_parameter('detect_hold').value)
        self._last = None   # last good detection (latched across flickers)
        self.fx = float(self.get_parameter('fx').value)
        self.fy = float(self.get_parameter('fy').value)
        self.cx = float(self.get_parameter('cx').value)
        self.cy = float(self.get_parameter('cy').value)

        # ── Publishers ────────────────────────────────────────────────────────
        self.pub_seen = self.create_publisher(Bool,    '/apriltag/seen',     10)
        self.pub_id   = self.create_publisher(Int32,   '/apriltag/id',       10)
        self.pub_dist = self.create_publisher(Float32, '/apriltag/distance', 10)
        self.pub_cx   = self.create_publisher(Float32, '/apriltag/center_x', 10)
        self.pub_size = self.create_publisher(Float32, '/apriltag/size_px',  10)
        self.pub_info = self.create_publisher(String,  '/apriltag/info',     10)
        # True ONLY on a real detection this frame (False when latched/held or
        # none) — lets the docking controller rotate on fresh data only.
        self.pub_fresh = self.create_publisher(Bool, '/apriltag/fresh', 10)

        # ── Subscriber for live param updates ────────────────────────────────
        self.create_subscription(String, '/apriltag/params', self._params_cb, 10)

        # ── Detector + camera ─────────────────────────────────────────────────
        self._make_detector()
        self.cap = None
        self._open_camera()

        # ── MJPEG stream (annotated) ──────────────────────────────────────────
        self._jpeg_lock = threading.Lock()
        self._latest_jpeg = None
        self._start_mjpeg_server()

        self._make_timer()
        self.get_logger().info(
            f'AprilTag detector ready — cam={self.camera_index} {self.width}x{self.height} '
            f'family={self.family} tag_size={self.tag_size}m rate={self.detect_rate}Hz '
            f'stream=http://<pi>:{MJPEG_PORT}/stream.mjpg')

    def _make_detector(self):
        self.detector = Detector(families=self.family, nthreads=2,
                                 quad_decimate=self.quad_decimate,
                                 quad_sigma=self.quad_sigma)

    # ── Camera / intrinsics ──────────────────────────────────────────────────
    def _intrinsics(self):
        fx = self.fx if self.fx > 1.0 else 0.9 * self.width
        fy = self.fy if self.fy > 1.0 else fx
        cx = self.cx if self.cx > 1.0 else self.width / 2.0
        cy = self.cy if self.cy > 1.0 else self.height / 2.0
        return fx, fy, cx, cy

    def _open_camera(self):
        if self.cap is not None:
            try: self.cap.release()
            except Exception: pass
        cap = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
        # Best-effort MJPG (higher fps on USB UVC cams like the C270; ignored if
        # the cam only does YUYV).
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        except Exception:
            pass
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # keep latency low — always newest frame
        self.cap = cap
        if cap.isOpened():
            self.width  = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))  or self.width
            self.height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.height
            self.get_logger().info(f'Camera {self.camera_index} opened {self.width}x{self.height}')
        else:
            self.get_logger().warn(
                f'Could not open camera index {self.camera_index} — will retry; '
                f'try a different index from the dashboard.')

    def _make_timer(self):
        period = 1.0 / max(1.0, self.detect_rate)
        self.timer = self.create_timer(period, self.loop)

    # ── Live param updates ────────────────────────────────────────────────────
    def _params_cb(self, msg: String):
        reopen = False
        rerate = False
        try:
            for part in msg.data.split(','):
                if not part.strip():
                    continue
                k, v = part.split('=')
                k = k.strip(); v = v.strip()
                if   k == 'tag_size':     self.tag_size = float(v)
                elif k == 'fx':           self.fx = float(v)
                elif k == 'fy':           self.fy = float(v)
                elif k == 'cx':           self.cx = float(v)
                elif k == 'cy':           self.cy = float(v)
                elif k == 'detect_rate':  self.detect_rate = float(v); rerate = True
                elif k == 'camera_index': self.camera_index = int(float(v)); reopen = True
                elif k == 'width':        self.width = int(float(v)); reopen = True
                elif k == 'height':       self.height = int(float(v)); reopen = True
                elif k == 'quad_decimate': self.quad_decimate = float(v); self._make_detector()
                elif k == 'quad_sigma':    self.quad_sigma = float(v);    self._make_detector()
                elif k == 'detect_hold':   self.detect_hold = max(0.0, float(v))
                elif k == 'family':
                    if v != self.family:
                        self.family = v
                        self._make_detector()
            if reopen:
                self._open_camera()
            if rerate:
                self.timer.cancel()
                self._make_timer()
            self.get_logger().info(
                f'Params updated — tag_size={self.tag_size} fx={self.fx} cx={self.cx} '
                f'rate={self.detect_rate} cam={self.camera_index} {self.width}x{self.height}')
        except Exception as e:
            self.get_logger().warn(f'Bad /apriltag/params "{msg.data}": {e}')

    # ── Main detect loop ──────────────────────────────────────────────────────
    def loop(self):
        if self.cap is None or not self.cap.isOpened():
            self._open_camera()
            self.pub_seen.publish(Bool(data=False))
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.pub_seen.publish(Bool(data=False))
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        fx, fy, cx, cy = self._intrinsics()
        try:
            dets = self.detector.detect(
                gray, estimate_tag_pose=True,
                camera_params=(fx, fy, cx, cy), tag_size=self.tag_size)
        except Exception as e:
            self.get_logger().warn(f'detect() failed: {e}')
            dets = []

        now = self.get_clock().now().nanoseconds * 1e-9

        if dets:
            # Fresh detection: nearest tag = largest apparent size. Latch it.
            d = max(dets, key=lambda t: self._size_px(t.corners))
            self._last = {
                'id': int(d.tag_id), 'size': self._size_px(d.corners),
                'cx': float(d.center[0]), 'dist': self._tag_z(d),
                'corners': np.asarray(d.corners, dtype=np.int32),
                'center': (int(d.center[0]), int(d.center[1])),
                'n': len(dets), 't': now,
            }
            self._emit(self._last, cx, held=False)
            self.pub_fresh.publish(Bool(data=True))
            self._draw(frame, self._last, cx, held=False)
            return

        self.pub_fresh.publish(Bool(data=False))
        # No detection THIS frame → hold the last good one for detect_hold sec so
        # a flickering miss doesn't read as "tag lost" (robot keeps adjusting).
        if self._last is not None and (now - self._last['t']) <= self.detect_hold:
            self._emit(self._last, cx, held=True)
            self._draw(frame, self._last, cx, held=True)
            return

        # Truly gone (no detection for the whole hold window).
        self._last = None
        self.pub_seen.publish(Bool(data=False))
        self.pub_info.publish(String(data=json.dumps(
            {'seen': False, 'img_w': self.width, 'img_h': self.height})))
        self._draw(frame, None, cx, held=False)

    def _emit(self, last, img_cx, held):
        """Publish a detection (real or latched) to all topics."""
        err = last['cx'] - img_cx
        self.pub_seen.publish(Bool(data=True))
        self.pub_id.publish(Int32(data=last['id']))
        self.pub_dist.publish(Float32(data=last['dist']))
        self.pub_cx.publish(Float32(data=last['cx']))
        self.pub_size.publish(Float32(data=last['size']))
        self.pub_info.publish(String(data=json.dumps({
            'seen': True, 'id': last['id'], 'distance': round(last['dist'], 3),
            'center_x': round(last['cx'], 1), 'size_px': round(last['size'], 1),
            'err_px': round(err, 1), 'img_w': self.width, 'img_h': self.height,
            'n': last.get('n', 1), 'held': held,
        })))

    @staticmethod
    def _tag_z(d):
        """Forward distance (m) = Z of pose_t, robust to numpy array shape."""
        if getattr(d, 'pose_t', None) is None:
            return 999.0
        pt = np.asarray(d.pose_t).reshape(-1)
        return float(pt[2]) if pt.size >= 3 else 999.0

    @staticmethod
    def _size_px(corners):
        # Mean of the 4 edge lengths — robust apparent-size metric.
        c = np.asarray(corners, dtype=float)
        s = 0.0
        for i in range(4):
            s += float(np.linalg.norm(c[i] - c[(i + 1) % 4]))
        return s / 4.0

    # ── Annotated MJPEG ───────────────────────────────────────────────────────
    def _draw(self, frame, last, cx, held):
        """Annotate the MJPEG frame. last=None → no tag; held=True → latched
        (drawn amber so you can see it's the held value, not a fresh detection)."""
        h, w = frame.shape[:2]
        cv2.line(frame, (int(cx), 0), (int(cx), h), (0, 200, 255), 1)  # image centre
        if last is not None:
            colour = (0, 255, 0) if not held else (0, 215, 255)        # green / amber
            cv2.polylines(frame, [last['corners']], True, colour, 2)
            cv2.circle(frame, last['center'], 4, (0, 0, 255), -1)
            tag = (f"id={last['id']} d={last['dist']:.2f}m sz={last['size']:.0f}px"
                   + ("  HELD" if held else ""))
            cv2.putText(frame, tag, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
        else:
            cv2.putText(frame, 'no tag', (8, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255), 2)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self._jpeg_lock:
                self._latest_jpeg = buf.tobytes()

    def _start_mjpeg_server(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):  # silence
                pass

            def do_GET(self):
                if self.path not in ('/stream.mjpg', '/'):
                    self.send_error(404); return
                self.send_response(200)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Content-Type',
                                 'multipart/x-mixed-replace; boundary=FRAME')
                self.end_headers()
                try:
                    while True:
                        with node._jpeg_lock:
                            jpg = node._latest_jpeg
                        if jpg is None:
                            time.sleep(0.05); continue
                        self.wfile.write(b'--FRAME\r\n')
                        self.send_header('Content-Type', 'image/jpeg')
                        self.send_header('Content-Length', str(len(jpg)))
                        self.end_headers()
                        self.wfile.write(jpg); self.wfile.write(b'\r\n')
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        try:
            self._httpd = ThreadingHTTPServer(('0.0.0.0', MJPEG_PORT), Handler)
            t = threading.Thread(target=self._httpd.serve_forever, daemon=True)
            t.start()
            self.get_logger().info(f'MJPEG stream on :{MJPEG_PORT}/stream.mjpg')
        except Exception as e:
            self.get_logger().warn(f'MJPEG server failed to start: {e}')

    def destroy_node(self):
        try:
            if self.cap is not None and self.cap.isOpened():
                self.cap.release()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = AprilTagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

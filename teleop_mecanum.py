#!/usr/bin/env python3
"""
Mecanum keyboard teleop — motor + actuator control.

  MOTOR:
  W   = Forward
  S   = Backward
  A   = Strafe Left
  D   = Strafe Right
  Q   = Rotate Left
  E   = Rotate Right
  X   = Stop motor

  ACTUATOR:
  L   = Lock
  U   = Unlock
"""
import sys
import tty
import termios
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

SPEED        = 1.0
STRAFE_SPEED = 1.0

MOTOR_KEYS = {
    'w': ('FORWARD',      ( SPEED,        0.0,  0.0)),
    's': ('BACKWARD',     (-SPEED,        0.0,  0.0)),
    'a': ('STRAFE LEFT',  ( 0.0,  STRAFE_SPEED, 0.0)),
    'd': ('STRAFE RIGHT', ( 0.0, -STRAFE_SPEED, 0.0)),
    'q': ('ROTATE LEFT',  ( 0.0,  0.0,  SPEED)),
    'e': ('ROTATE RIGHT', ( 0.0,  0.0, -SPEED)),
    'x': ('STOP',         ( 0.0,  0.0,  0.0)),
}

ACTUATOR_KEYS = {
    'l': ('LOCK',   'LOCK'),
    'u': ('UNLOCK', 'UNLOCK'),
}

BANNER = """
╔══════════════════════════════════════╗
║     MECANUM KEYBOARD TELEOP          ║
╠══════════════════════════════════════╣
║  MOTOR CONTROL:                      ║
║  W  →  FORWARD                       ║
║  S  →  BACKWARD                      ║
║  A  →  STRAFE LEFT                   ║
║  D  →  STRAFE RIGHT                  ║
║  Q  →  ROTATE LEFT                   ║
║  E  →  ROTATE RIGHT                  ║
║  X  →  STOP MOTOR                    ║
╠══════════════════════════════════════╣
║  ACTUATOR CONTROL:                   ║
║  L  →  LOCK                          ║
║  U  →  UNLOCK                        ║
╠══════════════════════════════════════╣
║  Ctrl+C  →  QUIT                     ║
╚══════════════════════════════════════╝
"""


def get_key():
    return sys.stdin.read(1)


def main():
    rclpy.init()
    node      = rclpy.create_node('teleop_mecanum')
    motor_pub = node.create_publisher(Twist,  '/cmd_vel',          10)
    act_pub   = node.create_publisher(String, '/actuator/command', 10)

    print(BANNER)

    fd       = sys.stdin.fileno()
    old_attr = termios.tcgetattr(fd)
    current_label = 'READY'
    last_act_key  = None

    try:
        tty.setraw(fd)
        while True:
            key = get_key()

            if key == '\x03':
                break

            # ── Actuator keys ──────────────────────────────────────────────────
            if key in ACTUATOR_KEYS:
                if key != last_act_key:
                    label, cmd_str = ACTUATOR_KEYS[key]
                    msg = String()
                    msg.data = cmd_str
                    act_pub.publish(msg)
                    current_label = label
                    last_act_key  = key
                    sys.stdout.write(f'\r  [{current_label:<22}]   ')
                    sys.stdout.flush()
                continue

            # ── Motor keys ─────────────────────────────────────────────────────
            last_act_key = None
            key_lower    = key.lower()
            cmd = Twist()

            if key_lower in MOTOR_KEYS:
                label, (vx, vy, wz) = MOTOR_KEYS[key_lower]
                cmd.linear.x  = vx
                cmd.linear.y  = vy
                cmd.angular.z = wz
                current_label = label
            else:
                current_label = 'STOP'

            motor_pub.publish(cmd)
            sys.stdout.write(f'\r  [{current_label:<22}]   ')
            sys.stdout.flush()

    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
        motor_pub.publish(Twist())
        print('\nStopped.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

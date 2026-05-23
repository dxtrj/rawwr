#!/usr/bin/env python3

import math
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan


class BeamAngleFinder(Node):
    def __init__(self, topic, max_distance, min_points):
        super().__init__('beam_angle_finder')

        self.topic = topic
        self.max_distance = max_distance
        self.min_points = min_points
        self.counter = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            LaserScan,
            self.topic,
            self.callback,
            qos
        )

        self.get_logger().info(f'Listening to {self.topic}')
        self.get_logger().info(f'Showing clusters closer than {self.max_distance:.2f} m')

    def callback(self, msg):
        self.counter += 1

        if self.counter % 10 != 0:
            return

        close_indices = []

        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min < r < self.max_distance:
                close_indices.append(i)

        if not close_indices:
            print('\nNo close beam-like points found.')
            return

        clusters = []
        current = [close_indices[0]]

        for idx in close_indices[1:]:
            if idx == current[-1] + 1:
                current.append(idx)
            else:
                if len(current) >= self.min_points:
                    clusters.append(current)
                current = [idx]

        if len(current) >= self.min_points:
            clusters.append(current)

        print('\nPossible close object / beam angle clusters:')
        print('--------------------------------------------')

        for c in clusters:
            start_i = c[0]
            end_i = c[-1]
            center_i = c[len(c) // 2]

            start_deg = math.degrees(msg.angle_min + start_i * msg.angle_increment)
            end_deg = math.degrees(msg.angle_min + end_i * msg.angle_increment)
            center_deg = math.degrees(msg.angle_min + center_i * msg.angle_increment)

            valid_ranges = [msg.ranges[i] for i in c if math.isfinite(msg.ranges[i])]
            min_range = min(valid_ranges) if valid_ranges else 0.0

            print(
                f'Angle range: {start_deg:8.2f}° to {end_deg:8.2f}° | '
                f'center: {center_deg:8.2f}° | '
                f'min distance: {min_range:.3f} m | '
                f'points: {len(c)}'
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--max-distance', type=float, default=0.60)
    parser.add_argument('--min-points', type=int, default=2)
    args = parser.parse_args()

    rclpy.init()
    node = BeamAngleFinder(args.topic, args.max_distance, args.min_points)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

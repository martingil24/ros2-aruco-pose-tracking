#!/usr/bin/env python3
"""Record the raw and filtered pose of one robot to a CSV file for offline analysis.

Usage (with the localization system running):
    python3 tools/record_poses.py --robot 2 --duration 30 --out docs/data/static_alpha0.5.csv

CSV columns: t (s since the first message), source (raw | filtered), id, x (m), y (m), heading (rad)
"""
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from aruco_interfaces.msg import RobotPose2DArray


class PoseRecorder(Node):
    def __init__(self, robot_id, writer):
        super().__init__('pose_recorder')
        self.robot_id = robot_id
        self.writer = writer
        self.t0 = None
        self.rows = {'raw': 0, 'filtered': 0}
        self.create_subscription(RobotPose2DArray, '/positions_raw',
                                 lambda msg: self.callback(msg, 'raw'), 10)
        self.create_subscription(RobotPose2DArray, '/positions',
                                 lambda msg: self.callback(msg, 'filtered'), 10)

    def callback(self, msg, source):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9  # camera image time
        if self.t0 is None:
            self.t0 = t
        for robot in msg.robots:
            if robot.id == self.robot_id:
                self.writer.writerow([f'{t - self.t0:.4f}', source, robot.id,
                                      robot.x, robot.y, robot.heading])
                self.rows[source] += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', type=int, required=True, help='robot (marker) ID to record')
    parser.add_argument('--duration', type=float, default=30.0, help='recording time [s]')
    parser.add_argument('--out', required=True, help='output CSV file')
    args = parser.parse_args()

    rclpy.init()
    with open(args.out, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'source', 'id', 'x', 'y', 'heading'])
        node = PoseRecorder(args.robot, writer)
        print(f'Recording robot {args.robot} for {args.duration:.0f} s -> {args.out}')
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f"Done: {node.rows['raw']} raw and {node.rows['filtered']} filtered samples")
        node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

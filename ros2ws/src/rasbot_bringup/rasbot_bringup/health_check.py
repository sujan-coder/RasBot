#!/usr/bin/env python3
"""Verify live RasBot topics, rates, battery, IMU, camera, LiDAR, and TF tree."""

import argparse
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Image, Imu, LaserScan
import tf2_ros


class HealthCheckNode(Node):
    def __init__(self, check_camera: bool, check_map: bool) -> None:
        super().__init__('rasbot_health_check')
        self.check_camera = check_camera
        self.check_map = check_map
        self.counts = {
            'scan': 0,
            'imu': 0,
            'odom': 0,
            'battery': 0,
            'camera': 0,
            'diag': 0,
            'map': 0,
        }
        self.last_battery = None
        self.last_scan_len = 0
        self.last_image_shape = None
        self.last_diag_msg = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(BatteryState, '/battery_state', self._on_battery, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        if check_camera:
            self.create_subscription(
                Image, '/camera/image_raw', self._on_camera, qos_profile_sensor_data
            )
        if check_map:
            self.create_subscription(OccupancyGrid, '/map', self._on_map, 10)

    def _on_scan(self, msg: LaserScan) -> None:
        self.counts['scan'] += 1
        self.last_scan_len = len(msg.ranges)

    def _on_imu(self, _msg: Imu) -> None:
        self.counts['imu'] += 1

    def _on_odom(self, _msg: Odometry) -> None:
        self.counts['odom'] += 1

    def _on_battery(self, msg: BatteryState) -> None:
        self.counts['battery'] += 1
        self.last_battery = (msg.voltage, msg.percentage * 100.0)

    def _on_camera(self, msg: Image) -> None:
        self.counts['camera'] += 1
        self.last_image_shape = (msg.width, msg.height, msg.encoding)

    def _on_diag(self, msg: DiagnosticArray) -> None:
        self.counts['diag'] += 1
        for st in msg.status:
            if 'rasbot_uart_bridge' in st.name:
                lvl = st.level[0] if isinstance(st.level, (bytes, bytearray)) else st.level
                self.last_diag_msg = f'{st.message} (level={lvl})'

    def _on_map(self, _msg: OccupancyGrid) -> None:
        self.counts['map'] += 1


def main() -> int:
    parser = argparse.ArgumentParser(description='RasBot live stack health check')
    parser.add_argument('--duration', type=float, default=6.0, help='Observation window in seconds')
    parser.add_argument('--no-camera', action='store_true', help='Skip camera topic check')
    parser.add_argument('--check-map', action='store_true', help='Require /map and map->odom TF')
    args = parser.parse_args()

    rclpy.init()
    node = HealthCheckNode(check_camera=not args.no_camera, check_map=args.check_map)
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = max(0.01, time.monotonic() - t0)

    tf_pairs = [
        ('odom', 'base_footprint'),
        ('base_footprint', 'base_link'),
        ('base_link', 'laser'),
        ('base_link', 'imu_link'),
        ('base_link', 'camera_optical_frame'),
    ]
    if args.check_map:
        tf_pairs.insert(0, ('map', 'odom'))

    tf_ok = {}
    for parent, child in tf_pairs:
        try:
            node.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            tf_ok[(parent, child)] = True
        except Exception:
            tf_ok[(parent, child)] = False

    print(f'=== RasBot Health Check ({elapsed:.1f}s) ===')
    required = ['scan', 'imu', 'odom', 'battery', 'diag']
    if not args.no_camera:
        required.append('camera')
    if args.check_map:
        required.append('map')

    failed = False
    for key in required:
        cnt = node.counts[key]
        hz = cnt / elapsed
        ok = cnt > 0
        if not ok:
            failed = True
        extra = ''
        if key == 'scan' and ok:
            extra = f' (beams={node.last_scan_len})'
        elif key == 'battery' and node.last_battery:
            extra = f' ({node.last_battery[0]:.2f}V, {node.last_battery[1]:.0f}%)'
        elif key == 'camera' and node.last_image_shape:
            w, h, enc = node.last_image_shape
            extra = f' ({w}x{h} {enc})'
        elif key == 'diag' and node.last_diag_msg:
            extra = f' [{node.last_diag_msg}]'
        print(f"  [{'OK' if ok else 'FAIL'}] {key:<8} count={cnt:<4} rate={hz:5.1f} Hz{extra}")

    print('--- TF Tree ---')
    for (parent, child), ok in tf_ok.items():
        if not ok:
            failed = True
        print(f"  [{'OK' if ok else 'FAIL'}] {parent} -> {child}")

    node.destroy_node()
    rclpy.shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

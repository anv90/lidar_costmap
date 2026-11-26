"""Nearest-object check for /scan (PLAN.md Phase 4.5; used with the real LiDAR in Phase 6).

Reads one LaserScan, prints its header fields and the nearest valid return:
    ros2 run lidar_costmap check_scan
    ros2 run lidar_costmap check_scan --ros-args -p expected_distance:=1.00 -p tolerance:=0.02

Ignores inf/NaN ranges and ranges below range_min (or above range_max).
Exit code 0 = PASS, 1 = FAIL or no scan received.
"""

import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TIMEOUT = 10.0  # s to wait for a scan


def nearest_return(scan):
    """Return (distance, angle_rad) of the nearest valid beam, or None if there is none."""
    best = None
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        if best is None or r < best[0]:
            best = (r, scan.angle_min + i * scan.angle_increment)
    return best


def main():
    rclpy.init()
    node = rclpy.create_node('check_scan')
    expected = float(node.declare_parameter('expected_distance', 1.00).value)
    tolerance = float(node.declare_parameter('tolerance', 0.02).value)

    received = []
    # Sensor-data QoS (best effort) works with both reliable and best-effort publishers.
    node.create_subscription(LaserScan, '/scan', received.append, qos_profile_sensor_data)

    # Monotonic clock for the timeout: ROS time can jump on WSL2 (PLAN.md 4.3).
    deadline = time.monotonic() + TIMEOUT
    while not received and rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    code = 1
    if not received:
        print(f'FAIL: no message on /scan within {TIMEOUT:.0f} s')
    else:
        scan = received[0]
        print(f'frame_id:  {scan.header.frame_id}')
        print(f'angle_min: {scan.angle_min:.4f} rad ({math.degrees(scan.angle_min):.1f} deg)')
        print(f'angle_max: {scan.angle_max:.4f} rad ({math.degrees(scan.angle_max):.1f} deg)')
        print(f'range_min: {scan.range_min:.3f} m')
        print(f'range_max: {scan.range_max:.3f} m')
        print(f'beams:     {len(scan.ranges)}')
        nearest = nearest_return(scan)
        if nearest is None:
            print('Nearest object: none (no valid returns)')
            print('FAIL: nothing detected')
        else:
            dist, angle = nearest
            print(f'Nearest object: {dist:.3f} m at {math.degrees(angle):.1f}°')
            ok = abs(dist - expected) <= tolerance
            print(f"{'PASS' if ok else 'FAIL'}: expected {expected:.2f} ± {tolerance:.2f} m")
            code = 0 if ok else 1

    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()

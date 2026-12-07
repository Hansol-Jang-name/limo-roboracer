#!/usr/bin/env python3
"""드라이버 준비 확인: 프로파일의 /scan, /odom 메시지가 실제로 들어올 때까지 기다린다(run.sh 가 사용).

  python3 wait_topics.py --robot limo_pro [--timeout 30]
끝: 둘 다 받으면 0, 시간 초과면 1 (못 받은 토픽 이름 출력).
"""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from robot_profile import add_args, load_profile


def main():
    ap = add_args(argparse.ArgumentParser())
    ap.add_argument('--timeout', type=float, default=30.0)
    a = ap.parse_args()
    T = load_profile(a.robot, a.calib)['topics']
    rclpy.init()
    n = rclpy.create_node('wait_topics')
    got = {}
    n.create_subscription(LaserScan, T['scan'], lambda m: got.setdefault('scan', time.time()), qos_profile_sensor_data)
    n.create_subscription(Odometry, T['odom'], lambda m: got.setdefault('odom', time.time()), qos_profile_sensor_data)
    t0 = time.time()
    while len(got) < 2 and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
    miss = [T[k] for k in ('scan', 'odom') if k not in got]
    n.destroy_node()
    rclpy.try_shutdown()
    if miss:
        print(f'못 받음: {", ".join(miss)} ({a.timeout:.0f} s)', flush=True)
        sys.exit(1)
    print(f'센서 OK: {T["scan"]}, {T["odom"]} ({time.time() - t0:.1f} s)', flush=True)


if __name__ == '__main__':
    main()

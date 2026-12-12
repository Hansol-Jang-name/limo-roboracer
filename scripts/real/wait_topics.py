#!/usr/bin/env python3
"""드라이버 점검(run.sh 가 사용): /scan, /odom, TF odom→base_link 가 들어올 때까지 기다린 뒤 2 s 동안 재서 한 줄로 출력.

  python3 wait_topics.py --robot limo_pro [--timeout 30]
출력 예: [점검] /scan 10.0 Hz  /odom 49.9 Hz  TF odom→base_link OK  /limo_status Ackermann·대기 11.8 V
끝: 주행에 필요한 것(/scan, /odom, TF)이 다 있으면 0, 아니면 1 (빠진 것과 원인 후보 출력).
"""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from robot_profile import add_args, load_profile

MODE = {0: '대기', 1: '코드 제어', 3: '조종기'}    # 실측(11-18·12-02). 그 밖의 값은 숫자로
MOTION = {0: '4륜(차동)', 1: 'Ackermann', 2: '메카넘'}


def main():
    ap = add_args(argparse.ArgumentParser())
    ap.add_argument('--timeout', type=float, default=30.0)
    a = ap.parse_args()
    P = load_profile(a.robot, a.calib)
    T, F = P['topics'], P['frames']
    rclpy.init()
    n = rclpy.create_node('wait_topics')
    cnt = {'scan': [], 'odom': [], 'status': []}
    last = {}
    n.create_subscription(LaserScan, T['scan'], lambda m: cnt['scan'].append(time.time()), qos_profile_sensor_data)
    n.create_subscription(Odometry, T['odom'], lambda m: cnt['odom'].append(time.time()), qos_profile_sensor_data)
    try:
        from limo_msgs.msg import LimoStatus

        def on_status(m):
            cnt['status'].append(time.time())
            last['status'] = m
        n.create_subscription(LimoStatus, T.get('status', '/limo_status'), on_status, 10)
    except ImportError:
        LimoStatus = None
    import tf2_ros
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)

    def tf_ok():
        try:
            buf.lookup_transform(F['odom'], F['base'], Time())
            return True
        except Exception:
            return False

    t0 = time.time()
    while time.time() - t0 < a.timeout and not (cnt['scan'] and cnt['odom'] and tf_ok()):
        rclpy.spin_once(n, timeout_sec=0.1)
    for k in cnt:                       # 주기는 지금부터 2 s 동안
        cnt[k] = []
    t1 = time.time()
    while time.time() - t1 < 2.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    dt = time.time() - t1
    hz = {k: len(v) / dt for k, v in cnt.items()}
    tf = tf_ok()
    st = last.get('status')
    parts = [f'{T["scan"]} {hz["scan"]:.1f} Hz', f'{T["odom"]} {hz["odom"]:.1f} Hz',
             f'TF {F["odom"]}→{F["base"]} {"OK" if tf else "없음"}']
    if st is not None:
        parts.append(f'{T.get("status", "/limo_status")} {MOTION.get(st.motion_mode, st.motion_mode)}·'
                     f'{MODE.get(st.control_mode, st.control_mode)} {st.battery_voltage:.1f} V')
    elif LimoStatus is not None:
        parts.append(f'{T.get("status", "/limo_status")} 없음')
    print('[점검] ' + '  '.join(parts), flush=True)
    bad = []
    if hz['scan'] < 1:
        bad.append('라이다(/scan) 안 들어옴 → 라이다 USB 선·전원, 드라이버 로그의 ydlidar 줄(포트·Device Failed)')
    if hz['odom'] < 1:
        if st is None and LimoStatus is not None:
            bad.append('모터보드 통신 없음(/odom·/limo_status 둘 다 없음) → 드라이버 로그의 "Open the serial port"·"Failed to open" 줄, 로봇 전원')
        elif st is not None and st.motion_mode != 1:
            bad.append('Ackermann 모드가 아님 → 바퀴 빨간 노브를 올려 Ackermann(앞 LED 녹색)으로, 드라이버 재시작')
        else:
            bad.append('/odom 안 들어옴 → 드라이버 로그 확인')
    elif not tf:
        bad.append(f'TF {F["odom"]}→{F["base"]} 없음(EKF) → 드라이버 로그의 ekf 줄')
    if st is not None and st.motion_mode != 1 and hz['odom'] >= 1:
        print('[점검] 경고: Ackermann 모드가 아님 → 바퀴 노브 확인', flush=True)
    if st is not None and 0 < st.battery_voltage < 11.0:
        print(f'[점검] 경고: 배터리 {st.battery_voltage:.1f} V → 교체 권장', flush=True)
    n.destroy_node()
    rclpy.try_shutdown()
    for b in bad:
        print('[점검] 문제: ' + b, flush=True)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()

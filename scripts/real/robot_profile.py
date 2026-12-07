#!/usr/bin/env python3
"""로봇 프로파일 로더 + 명령 발행 + 스캔 필터 (LIMO1 / LIMO Pro 공용).

사용 예:
    from robot_profile import load_profile, CmdSender, scan_valid
    prof = load_profile('limo_pro')                 # 또는 'limo1', 또는 yaml 경로
    prof = load_profile('limo_pro', calib='calib_1253.yaml')   # 로봇별 보정값 덮어쓰기
    cmd = CmdSender(node, prof)
    cmd.send(0.3, 0.2)       # 속도 0.3 m/s, 중심 조향각 0.2 rad(+ = 좌회전)
    cmd.stop()
    ang, rng = scan_valid(scan_msg, prof)            # 유효한 점만 (각도 rad, 거리 m)

로봇 호스트에서 설치 없이 돌도록 표준 라이브러리 + PyYAML + numpy + rclpy 메시지만 쓴다.
"""
import math
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PROFILE_DIR = os.path.normpath(os.path.join(HERE, '..', '..', 'config', 'robots'))


def _merge(base, over):
    """over의 값으로 base를 재귀적으로 덮어쓴 새 dict."""
    out = dict(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def _find(path_or_name):
    if os.path.isfile(path_or_name):
        return path_or_name
    p = os.path.join(PROFILE_DIR, path_or_name if path_or_name.endswith('.yaml') else path_or_name + '.yaml')
    if os.path.isfile(p):
        return p
    names = sorted(f[:-5] for f in os.listdir(PROFILE_DIR) if f.endswith('.yaml') and not f.startswith('calib'))
    raise FileNotFoundError(f'프로파일 없음: {path_or_name} (가능: {", ".join(names)})')


def load_profile(name, calib=None):
    """프로파일 dict 반환. calib = 로봇별 보정 yaml(같은 구조의 일부만 적어도 됨)."""
    with open(_find(name)) as f:
        prof = yaml.safe_load(f)
    if calib:
        with open(_find(calib)) as f:
            prof = _merge(prof, yaml.safe_load(f))
    return prof


def add_args(parser):
    """argparse에 --robot, --calib 옵션 추가."""
    parser.add_argument('--robot', required=True, help='limo1 | limo_pro | 프로파일 yaml 경로')
    parser.add_argument('--calib', default=None, help='로봇별 보정 yaml (선택)')
    return parser


class SteerLearner:
    """주행 중 조향 자동 보정: 실제 중심 조향각 = k × 조향 명령 + b 를 RLS(가중 최소제곱, 오래된 값은 천천히 잊음)로 추정.

    실제 조향각 = atan(L·ω/v), ω = IMU 회전 속도(정지 중 편향 제거), v = 바퀴 odom 속도.
    명령은 반응 지연(delay)만큼 앞의 값을 쓰고, 그 직전 구간 명령이 거의 일정할 때만 표본으로 쓴다.
    로봇마다 다른 조향 배율·0점(시험 때 어떤 Pro 를 받을지 모름)을 보정 파일 없이 맞추는 용도.
    """
    K_LIM = (0.45, 1.4)
    B_LIM = 0.10

    def __init__(self, L, k0=1.0, b0=0.0, delay=0.15, lam=0.997):
        import numpy as np
        self.np = np
        self.L, self.delay, self.lam = L, delay, lam
        self.th = np.array([k0, b0], float)
        self.P = np.diag([0.04, 0.0006])         # 사전 불확실성: 배율 ±0.2, 0점 ±0.025 rad
        self.hist = []                           # (시각, 조향 명령, 속도 명령)
        self.bias, self.nb = 0.0, 0
        self.n = 0

    def add_cmd(self, t, s, v):
        self.hist.append((t, s, v))
        while self.hist and t - self.hist[0][0] > 1.0:
            self.hist.pop(0)

    def update(self, t, v, w):
        """IMU 한 표본. 반환: 표본으로 썼으면 True."""
        np = self.np
        last_v = self.hist[-1][2] if self.hist else 0.0
        if abs(v) < 0.01 and abs(last_v) < 1e-3:           # 정지: 자이로 편향
            self.nb += 1
            self.bias += (w - self.bias) / min(self.nb, 200)
            return False
        if abs(v) < 0.25 or not self.hist:
            return False
        tc = t - self.delay
        win = [h for h in self.hist if tc - 0.25 <= h[0] <= tc]
        if len(win) < 3:
            return False
        ss = [h[1] for h in win]
        if max(ss) - min(ss) > 0.02 or abs(ss[-1]) > 0.35:  # 명령이 변하는 중 / 조향 한계 근처(포화)는 제외
            return False
        wb = w - self.bias
        if abs(v * wb) > 1.5:                               # 미끄러질 만한 횡가속도는 제외
            return False
        d = math.atan(self.L * wb / v)
        x = np.array([ss[-1], 1.0])
        r = d - x @ self.th
        if abs(r) > 0.12:                                   # 튀는 값(충돌·바퀴 들림 등)
            return False
        Px = self.P @ x
        g = Px / (self.lam + x @ Px)
        self.th = self.th + g * r
        self.P = (self.P - np.outer(g, Px)) / self.lam
        sc = max(self.P[0, 0] / 0.04, self.P[1, 1] / 0.0006, 1.0)   # 직진만 오래 해도 공분산이 무한히 커지지 않게
        self.P = self.P / sc
        self.th[0] = min(max(self.th[0], self.K_LIM[0]), self.K_LIM[1])
        self.th[1] = min(max(self.th[1], -self.B_LIM), self.B_LIM)
        self.n += 1
        return True


class CmdSender:
    """원하는 (속도, 중심 조향각)을 로봇 종류에 맞는 메시지로 바꿔 발행한다.

    보정: 실제 조향 = 명령 × steer_scale + steer_trim 이라고 보고 역으로 명령을 계산한다.
          실제 속도 = 명령 × speed_scale.
    """

    def __init__(self, node, prof, qos=10):
        self.prof = prof
        c = prof['command']
        self.kind = c['type']
        self.steer_max = float(c['steer_max'])
        self.speed_max = float(c['speed_max'])
        self.L = float(prof['vehicle']['wheelbase'])
        cal = prof.get('calib', {}) or {}
        self.steer_scale = float(cal.get('steer_scale', 1.0)) or 1.0
        self.steer_trim = float(cal.get('steer_trim', 0.0))
        self.speed_scale = float(cal.get('speed_scale', 1.0)) or 1.0
        topic = prof['topics']['cmd']
        if self.kind == 'twist':
            from geometry_msgs.msg import Twist
            self._Msg = Twist
        elif self.kind == 'ackermann':
            from ackermann_msgs.msg import AckermannDrive
            self._Msg = AckermannDrive
        else:
            raise ValueError(f'알 수 없는 command.type: {self.kind}')
        self.pub = node.create_publisher(self._Msg, topic, qos)
        self.last = (0.0, 0.0)   # 실제로 보낸 (속도, 조향 명령)
        self.lr = None

    def enable_learning(self, node, get_v, log=print, group=None, min_samples=40):
        """주행 중 조향 자동 보정 켜기(SteerLearner). get_v() = 지금 실제 속도(m/s). IMU 토픽은 프로파일 topics.imu."""
        import time as _t
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        k, tr = self.steer_scale, self.steer_trim
        self.lr = SteerLearner(self.L, k0=k, b0=-k * tr)
        self._lr_state = {'t_apply': 0.0, 't_log': 0.0, 'k_dec': 0}
        self._lr_min = min_samples
        self._lr_log = log
        self._clock = _t.monotonic

        def on_imu(m):
            st = self._lr_state
            st['k_dec'] += 1
            if st['k_dec'] % 5:                  # 100 Hz → 20 Hz
                return
            t = self._clock()
            self.lr.update(t, get_v(), m.angular_velocity.z)
            if self.lr.n >= self._lr_min and t - st['t_apply'] > 0.5:
                st['t_apply'] = t
                kk, bb = float(self.lr.th[0]), float(self.lr.th[1])
                # 천천히 옮긴다(0.5 s 마다 배율 ±0.01, 0점 ±0.002 rad): 커브 도중 조향 세기가 갑자기 바뀌면 출렁임
                self.steer_scale += max(-0.01, min(0.01, kk - self.steer_scale))
                self.steer_trim += max(-0.002, min(0.002, -bb / kk - self.steer_trim))
            if t - st['t_log'] > 5.0 and self.lr.n > 0:
                st['t_log'] = t
                self._lr_log(f'[조향 자동보정] 배율 {self.steer_scale:.3f}, 0점 {self.steer_trim:+.4f} rad '
                             f'(표본 {self.lr.n}{", 적용 중" if self.lr.n >= self._lr_min else ", 모으는 중"}, '
                             f'자이로 편향 {self.lr.bias:+.4f})')
        node.create_subscription(Imu, self.prof['topics']['imu'], on_imu, qos_profile_sensor_data, callback_group=group)
        log(f'[조향 자동보정] 켬: 시작값 배율 {k:.3f}, 0점 {tr:+.4f} rad (IMU {self.prof["topics"]["imu"]})')

    def raw(self, v, steer):
        """보정·제한 적용 후 (속도 명령, 조향 명령) 계산만 한다(발행 안 함)."""
        v_cmd = max(-self.speed_max, min(self.speed_max, v / self.speed_scale))
        s_cmd = steer / self.steer_scale + self.steer_trim
        s_cmd = max(-self.steer_max, min(self.steer_max, s_cmd))
        return v_cmd, s_cmd

    def send(self, v, steer):
        """v: m/s(+ 전진), steer: 원하는 중심 조향각 rad(+ 좌회전)."""
        v_cmd, s_cmd = self.raw(v, steer)
        m = self._Msg()
        if self.kind == 'twist':
            # LIMO1 드라이버는 r = v/ω 로 조향을 정한다 → ω = v·tan(δ)/L
            # (정지 상태(v=0)에서는 조향 명령을 줄 수 없다)
            m.linear.x = v_cmd
            m.angular.z = v_cmd * math.tan(s_cmd) / self.L
        else:
            m.speed = v_cmd
            m.steering_angle = s_cmd
        self.pub.publish(m)
        self.last = (v_cmd, s_cmd)
        if self.lr is not None:
            self.lr.add_cmd(self._clock(), s_cmd, v_cmd)

    def stop(self, n=5):
        for _ in range(n):
            self.send(0.0, 0.0)


def scan_valid(msg, prof):
    """LaserScan에서 유효한 점만 (각도 배열, 거리 배열)로 반환.

    각도는 메시지의 angle_min/angle_increment/ranges 길이로 계산한다(점 수·범위를 가정하지 않음).
    0, inf, nan, 프로파일 range 밖, 차체 안(넓은 각도에서 자기 바퀴·몸체가 찍힘, 시뮬 Pro ±101° 밖)은 버린다.
    """
    import numpy as np
    r = np.asarray(msg.ranges, dtype=float)
    a = msg.angle_min + msg.angle_increment * np.arange(r.size)
    lo = max(float(prof['lidar']['range_min']), float(msg.range_min))
    hi = min(float(prof['lidar']['range_max']), float(msg.range_max))
    ok = np.isfinite(r) & (r >= lo) & (r <= hi)
    v = prof['vehicle']
    m = float(prof['lidar'].get('self_margin', 0.03))
    xb = float(prof['lidar'].get('x_offset', 0.0)) + r * np.cos(a)       # base_link 기준
    yb = r * np.sin(a)
    L2, W2 = v['length'] / 2, v['width'] / 2
    body = (np.abs(xb) <= L2 + m) & (np.abs(yb) <= W2 + m)                # 차체·바퀴(예전과 같음)
    if 'self_margin_front' in prof['lidar']:
        # 앞쪽은 차 앞 끝까지만 위 상자(바퀴 여유 m), 그 앞 범퍼 구간은 범퍼 크기 + 작은 여유만 버림 → 범퍼에 닿은 물체도 보이게
        mf = float(prof['lidar']['self_margin_front'])
        bf = float(v.get('bumper_front', 0.0))
        bw = W2 + float(v.get('bumper_side', 0.0)) + mf
        body = ((xb >= -(L2 + m)) & (xb <= L2) & (np.abs(yb) <= W2 + m)) | \
               ((xb > L2) & (xb < L2 + bf) & (np.abs(yb) <= bw))     # 범퍼 앞면 바깥은 전부 살림
    ok &= ~body
    return a[ok], r[ok]


if __name__ == '__main__':
    # 프로파일 확인용: python3 robot_profile.py limo_pro
    import sys
    p = load_profile(sys.argv[1] if len(sys.argv) > 1 else 'limo_pro',
                     sys.argv[2] if len(sys.argv) > 2 else None)
    print(yaml.safe_dump(p, allow_unicode=True, sort_keys=False))

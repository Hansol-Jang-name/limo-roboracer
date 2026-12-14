#!/usr/bin/env python3
"""위치추정: 파티클 필터(likelihood field) → TF map→odom.

  python3 localizer.py --map maps/real/NAME.yaml --robot limo_pro [--init x y yaw] [--sim]
- 지도: loop_mapper/raceline 형식(pgm/yaml). 초기 자세: --init 없으면 NAME_traj.csv 마지막 줄(= 출발 pose).
- 움직임: TF odom→base_link 변화량(odom_tf.py 또는 로봇 EKF) + 잡음.
- 관측: 스캔 빔(차체·무효 점 제외)을 고르게 N_BEAMS개 골라 지도 벽까지 거리로 우도 계산(점 수·각도 범위는 메시지 그대로).
- 재초기화: RViz "2D Pose Estimate"(/initialpose) — 대회 규정상 initial guess 허용.
- 자동 위치 찾기(--search, 제공 지도처럼 출발 pose 모를 때 기본): 출발 신호(/race/go) 전까지 정지 스캔 5장으로
  1초마다 지도 전체(레이스라인이 있으면 그 근처·주행 방향 후보)를 탐색(global_loc.py) → 확정되면 그 자리로 재초기화.
  차를 들어서 옮겨도 다시 찾는다. /race/go 후에는 보통 추적. /race/relocalize 받으면 현재 위치 반경 1 m 재탐색(정지·재출발용).
- 출력: TF map→odom, /pf/pose(PoseWithCovarianceStamped), 상태 줄(점수 = 빔이 벽에 맞는 비율).
"""
import argparse
import math
import os
import threading
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from global_loc import GlobalLoc, drop_foreground, HYP_MIN_SCORE
from robot_profile import add_args, load_profile, scan_valid
from rt_common import yaw_of

N_PART = 600
N_BEAMS = 60
SIGMA = 0.08            # 빔 끝점-벽 거리 표준편차(m): 지도 오차·덕트 주름 포함
Z_RAND = 0.15           # 지도에 없는 점(사람·덕트 틈 너머·잡음) 몫. 작으면 그런 점이 자세를 끌어당김
D_MAX = 1.0             # 거리장 상한(m)
A_TRANS, A_ROT = 0.03, 0.03     # 움직임 잡음: 이동량·회전량에 비례. odom(바퀴+IMU)이 1~3 %로 정확 →
                                 # 10 %면 U턴(원호 통로, 원 중심 회전 방향은 라이다로 구분 불가)에서 진행 방향으로 0.4 m·11° 흘러감(시뮬)
A_FLOOR = (0.005, 0.005, 0.005)  # 매 갱신 최소 잡음 (m, m, rad)
UPD_DIST, UPD_ANG = 0.03, math.radians(2)
SEARCH_PERIOD = 1.0     # 자동 위치 찾기 주기(s)
SEARCH_SCANS = 5        # 평균할 정지 스캔 수(최소 3)
RELOC_RADIUS = 1.0      # 재위치(/race/relocalize): 현재 추정 반경(m)
LOST_SCORE, LOST_SPREAD, LOST_SEC = 0.45, 0.25, 2.0   # 위치 불확실 경고: 점수 < 0.45 또는 퍼짐 > 0.25 m 가 2 s 이상
                                                      # (정상: 시뮬 점수 0.77~0.98·퍼짐 ≤ 0.08 m, 실차 12-02 사람 많은 열린 방 0.62~0.75)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_map(path):
    m = yaml.safe_load(open(path))
    img_path = os.path.join(os.path.dirname(path), m['image'])
    with open(img_path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    img = img[::-1]                                   # 행 0 = 아래(y 최소)
    occ = img < 50
    res = float(m['resolution'])
    dist = distance_transform_edt(~occ) * res
    return np.minimum(dist, D_MAX).astype(np.float32), res, float(m['origin'][0]), float(m['origin'][1]), img


class Localizer(Node):
    def __init__(self, prof, mp, init, sim, search=False, line=None):
        super().__init__('localizer', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=sim)])
        self.prof = prof
        self.fm, self.fo, self.fb = 'map', prof['frames']['odom'], prof['frames']['base']
        self.dist, self.res, self.ox, self.oy, img = load_map(mp)
        self.H, self.W = self.dist.shape
        self.free_idx = np.argwhere(img > 250)            # 전역 재초기화용
        # 자동 위치 찾기: mode = search(출발 전 반복 탐색) / hold(수동 지정) / track(주행 중 추적)
        self.gl = GlobalLoc(self.dist, self.res, self.ox, self.oy, img > 250, img < 50)
        if line is not None and len(line) > 10:
            self.gl.line_cands(line)
        self.mode = 'search' if search else 'track'
        self.found = not search
        self.reloc_center = None
        self.sbuf = deque(maxlen=SEARCH_SCANS)
        self.s_busy = False
        self.s_res = None
        self.s_gen = 0                  # 탐색 회차: 모드가 바뀌면 증가 → 이전 회차 결과(늦게 끝난 스레드)는 버림
        self.t_search = 0.0
        self.t_status = 0.0
        self.create_subscription(Empty, '/race/go', self.on_go, 10)
        self.create_subscription(Empty, '/race/relocalize', self.on_reloc, 10)
        # 위치 확정 상태(주행 노드: 재위치 확정 전에는 SWB 를 올려도 기다림)
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.pub_ok = self.create_publisher(Bool, '/race/loc_ok', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.loc_ok = None
        self.create_timer(0.5, self.send_ok)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self, spin_thread=False)
        self.tfb = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/pf/pose', 10)
        self.create_subscription(LaserScan, prof['topics']['scan'], lambda m: self.pending.append(m), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_init, 10)
        self.pending = []
        self.lx = None
        self.rng = np.random.default_rng(0)
        self.reset(*init, 0.10, math.radians(5))
        self.last_odom = None           # 마지막 갱신 때 odom 자세
        self.est = np.array(init, float)
        self.m2o = None                 # (x, y, yaw) map→odom
        self.score = 0.0
        self.nupd = 0
        self.t_proc = []
        self.t_bad = None               # 위치 불확실이 시작된 시각
        self.t_warn = 0.0
        # 여러 후보 추적(모양이 같은 구간에서 애매): 파티클마다 후보 번호. 추정 = 가중치 합이 가장 큰 후보
        self.lab = None
        self.hyps = []
        self.best_lab = None
        self.n_one = 0
        self.pub_jump = self.create_publisher(Empty, '/race/loc_jump', 10)

    def reset(self, x, y, th, sxy, sth):
        self.p = np.column_stack([x + sxy * self.rng.standard_normal(N_PART),
                                  y + sxy * self.rng.standard_normal(N_PART),
                                  th + sth * self.rng.standard_normal(N_PART)])
        self.w = np.full(N_PART, 1.0 / N_PART)
        self.lab = None
        self.get_logger().info(f'초기화 ({x:.2f}, {y:.2f}, {math.degrees(th):.1f}°)')

    def on_init(self, m):
        p = m.pose.pose
        self.reset(p.position.x, p.position.y, yaw_of(p.orientation), 0.15, math.radians(8))
        self.last_odom = None
        if self.mode == 'search':
            self.mode = 'hold'
            print('[위치 OK] 수동 지정 완료 (2D Pose Estimate) → 자동 찾기 멈춤', flush=True)
        else:
            print('[위치 OK] 수동 지정 완료 (2D Pose Estimate)', flush=True)
        self.found = True

    def send_ok(self, force=False):
        ok = bool(self.found)
        if force or ok != self.loc_ok:
            self.loc_ok = ok
            self.pub_ok.publish(Bool(data=ok))

    def on_go(self, _):
        if self.mode != 'track':
            if not self.found:
                print('[위치] 경고: 위치 확정 전에 출발 신호', flush=True)
            self.mode = 'track'
            self.reloc_center = None
            self.s_gen += 1
            self.s_res = None

    def on_reloc(self, _):
        """정지·재출발: 현재 추정 위치 반경 1 m 에서 다시 찾기(심판이 방향만 바꿔 놓음). 출발 신호로 추적 복귀"""
        self.mode = 'search'
        self.found = False
        self.send_ok()
        self.reloc_center = (float(self.est[0]), float(self.est[1]))
        self.sbuf.clear()
        self.s_gen += 1
        self.s_res = None
        self.t_search = 0.0
        print(f'[위치] 재위치 시작: ({self.est[0]:.2f}, {self.est[1]:.2f}) 반경 {RELOC_RADIUS} m', flush=True)

    # ---------- 자동 위치 찾기 ----------
    def moved_check(self, m, od):
        """출발 전·재위치 중 확정된 뒤 차를 들어 옮기면(또는 돌려 놓으면) 확정을 풀고 다시 찾는다.
        (확정을 그대로 두면 옮긴 직후 Enter 를 눌렀을 때 옛 위치로 출발) 판단: odom 이 5 cm/5° 넘게 변함(돌리면 IMU 가 잡음)
        또는 확정 때 스캔과 비교해 빔 40 % 이상이 0.15 m 넘게 달라진 스캔이 2장 연속(들어서 옮기면 바퀴 odom 은 그대로).
        직전 스캔과 비교하면 한 번에 옮겨 놓은 경우 변화가 한 장에만 생겨 못 잡는다(시뮬 순간이동에서 확인)."""
        rr = np.asarray(m.ranges, np.float32)
        if not self.found or self.mode != 'search':
            self.od_found = self.rr_found = None
            self.n_diff = 0
            return
        if getattr(self, 'od_found', None) is None or getattr(self, 'rr_found', None) is None:
            self.od_found, self.rr_found, self.n_diff = np.array(od), rr, 0
            return
        o, ref = self.od_found, self.rr_found
        moved = (math.hypot(od[0] - o[0], od[1] - o[1]) > 0.05
                 or abs(math.atan2(math.sin(od[2] - o[2]), math.cos(od[2] - o[2]))) > math.radians(5))
        if ref.size == rr.size:
            rmin = float(self.prof['lidar'].get('range_min', 0.1))
            v = np.isfinite(rr) & np.isfinite(ref) & (rr > rmin) & (ref > rmin)
            frac = float((np.abs(rr[v] - ref[v]) > 0.15).mean()) if v.sum() > 20 else 0.0
            self.n_diff = self.n_diff + 1 if frac > 0.4 else 0
            moved = moved or self.n_diff >= 2
        if moved:
            self.found = False
            self.od_found = self.rr_found = None
            self.n_diff = 0
            self.sbuf.clear()
            self.s_gen += 1
            self.s_res = None
            self.send_ok()
            print('[위치] 차가 옮겨짐 → 다시 찾는 중 (확정 전 Enter = 출발 예약)', flush=True)

    def collect(self, m, od):
        """탐색용 정지 스캔 모음(base 좌표 끝점). 차가 움직이면(들어서 옮김 포함) 모은 것 버림"""
        self.moved_check(m, od)
        a, r = scan_valid(m, self.prof)
        a, r, self.n_fg = drop_foreground(a, r)      # 상대 차·장애물처럼 앞에 떠 있는 작은 물체는 위치 찾기에서 뺀다
        if r.size < 10 or self.lx is None:
            return
        lx, ly, lt = self.lx
        pts = np.stack([lx + r * np.cos(a + lt), ly + r * np.sin(a + lt)], 1)
        if self.sbuf:
            o0 = self.sbuf[0][0]
            if math.hypot(od[0] - o0[0], od[1] - o0[1]) > 0.02 or abs(math.atan2(math.sin(od[2] - o0[2]), math.cos(od[2] - o0[2]))) > math.radians(2):
                self.sbuf.clear()
        self.sbuf.append((np.array(od), pts))

    def maybe_search(self):
        if self.mode != 'search':
            return
        if self.s_res is not None:
            res, self.s_res = self.s_res, None
            if res[0] == self.s_gen:            # 지금 회차 결과만(출발 직전에 돌던 탐색이 나중에 끝나도 무시)
                self.apply_search(*res[1:])
        now = time.monotonic()
        if self.s_busy or now - self.t_search < SEARCH_PERIOD or len(self.sbuf) < 3:
            return
        self.t_search = now
        self.s_busy = True
        scans = [p for _, p in self.sbuf]
        od = self.sbuf[-1][0]
        center = self.reloc_center
        gen = self.s_gen

        def run():
            t0 = time.perf_counter()
            try:
                self.gl.set_origin(self.lx[:2])
                R = self.gl.search_multi(scans) if center is None else self.gl.search_multi(scans, center=center, radius=RELOC_RADIUS)
                self.s_res = (gen, R, od, time.perf_counter() - t0)
            except Exception as e:      # 탐색 실패가 위치추정 전체를 멈추지 않게
                print(f'[위치] 탐색 오류: {e}', flush=True)
            self.s_busy = False
        threading.Thread(target=run, daemon=True).start()

    def apply_search(self, R, od, dt):
        if self.mode != 'search' or R['pose'] is None:
            return
        now = time.monotonic()
        x, y, th = R['pose']
        hyps = R.get('hyps') or []
        # 후보 여럿, 또는 점수가 확정 기준에 못 미치는 후보 하나(현장이 지도와 많이 다름) → 출발은 가능하게, 달리면서 가려냄/바로잡음
        if not R['ok'] and hyps and (len(hyps) >= 2 or R['score'] >= HYP_MIN_SCORE):
            self.apply_multi(hyps, R, od, dt, now)
            return
        if R['ok']:
            # 정지 상태에서 탐색마다 앞뒤 2~5 cm 흔들림 → 0.15 m / 5° 넘게 다를 때만 다시 잡음(차를 옮긴 경우)
            moved = (not self.found or math.hypot(x - self.est[0], y - self.est[1]) > 0.15
                     or abs(math.atan2(math.sin(th - self.est[2]), math.cos(th - self.est[2]))) > math.radians(5))
            if moved or self.lab is not None:
                self.p = np.column_stack([x + 0.03 * self.rng.standard_normal(N_PART), y + 0.03 * self.rng.standard_normal(N_PART),
                                          th + math.radians(1) * self.rng.standard_normal(N_PART)])
                self.w = np.full(N_PART, 1.0 / N_PART)
                self.lab = None
                self.est = np.array([x, y, th])
                yo = th - od[2]
                cy, sy = math.cos(yo), math.sin(yo)
                self.m2o = (x - (cy * od[0] - sy * od[1]), y - (sy * od[0] + cy * od[1]), yo)
                self.last_odom = np.array(od)
            if moved or not self.found or now - self.t_status > 15.0:
                self.t_status = now
                print(f'[위치] 확정 ({x:.2f}, {y:.2f}, {math.degrees(th):.0f}°) 점수 {R["score"]:.2f} / 2등 {R["second"]:.2f} '
                      f'({dt:.1f} s) → ' + ('SWB 위 = 재출발' if self.reloc_center is not None else '엔터로 출발 가능'), flush=True)
            self.found = True
            self.send_ok()
        elif now - self.t_status > 3.0:
            self.t_status = now
            print(f'[위치] 애매: 1등 ({x:.2f}, {y:.2f}, {math.degrees(th):.0f}°) {R["score"]:.2f} / 2등 {R["second"]:.2f} '
                  f'→ 차를 조금 옮기거나 RViz 2D Pose Estimate', flush=True)

    def apply_multi(self, hyps, R, od, dt, now):
        """정지 스캔으로는 구분 안 되는 후보 여러 곳(모양이 같은 구간): 후보마다 파티클을 나눠 뿌리고 출발 가능.
        달리다가 모양이 달라지는 곳에서 틀린 후보의 파티클이 사라지면 하나로 정리된다(estimate/prune).
        추정 자세 = 가중치 합이 가장 큰 후보 → 주행 중 1등 후보가 바뀌면 /race/loc_jump(주행 노드가 레이스라인 다시 맞춤)"""
        near = lambda h, g: (math.hypot(h[0] - g[0], h[1] - g[1]) < 0.15                    # noqa: E731
                             and abs(math.atan2(math.sin(h[2] - g[2]), math.cos(h[2] - g[2]))) < math.radians(5))
        # 정지 중 탐색마다 후보 목록이 조금씩 달라짐(원호 위 연속 후보) → 상위 3개가 기존 후보 근처면 그대로 둠
        same = self.lab is not None and all(any(near(h, g) for g in self.hyps) for h in hyps[:3])
        if not same:
            k = len(hyps)
            lab = np.arange(N_PART) % k
            H = np.array(hyps)[lab]
            # 후보 사이(원호 위 연속 후보 간격 ~0.15~0.3 m)도 덮도록 조금 넓게
            self.p = np.column_stack([H[:, 0] + 0.07 * self.rng.standard_normal(N_PART), H[:, 1] + 0.07 * self.rng.standard_normal(N_PART),
                                      H[:, 2] + math.radians(4) * self.rng.standard_normal(N_PART)])
            self.w = np.full(N_PART, 1.0 / N_PART)
            self.lab = lab
            self.hyps = [tuple(h) for h in hyps]
            self.best_lab = 0
            self.n_one = 0
            x, y, th = hyps[0]
            self.est = np.array([x, y, th])
            yo = th - od[2]
            cy, sy = math.cos(yo), math.sin(yo)
            self.m2o = (x - (cy * od[0] - sy * od[1]), y - (sy * od[0] + cy * od[1]), yo)
            self.last_odom = np.array(od)
        if not same or not self.found or now - self.t_status > 15.0:
            self.t_status = now
            print(f'[위치] 후보 {len(hyps)}곳(모양이 같은 구간, 점수 {R["score"]:.2f} / {R["second"]:.2f}): '
                  + ', '.join(f'({h[0]:.1f}, {h[1]:.1f}, {math.degrees(h[2]):.0f}°)' for h in hyps[:4]) + (' …' if len(hyps) > 4 else '')
                  + f' ({dt:.1f} s) → ' + ('SWB 위 = 재출발' if self.reloc_center is not None else '엔터로 출발 가능') + '(달리면서 가려냄)', flush=True)
        self.found = True
        self.send_ok()

    def prune(self):
        """여러 후보 추적 중: 추정 = 가중치 합이 가장 큰 후보의 파티클.
        추정이 0.4 m / 20° 넘게 튀면(멀리 떨어진 후보로 바뀜) /race/loc_jump. 이웃 후보(원호 위 0.15~0.3 m)로 옮겨 가는 건 그냥 둠.
        추정 주변(0.5 m, 20°)에 가중치 99.5 % 가 5번 연속 모이면 나머지를 버리고 하나로 확정"""
        if self.lab is None:
            return None
        k = len(self.hyps)
        ws = np.bincount(self.lab, weights=self.w, minlength=k)
        b = int(np.argmax(ws))
        m = self.lab == b
        e = self.estimate(m)
        if self.best_lab is not None and self.mode == 'track':
            o = self.est
            if (math.hypot(e[0] - o[0], e[1] - o[1]) > 0.4
                    or abs(math.atan2(math.sin(e[2] - o[2]), math.cos(e[2] - o[2]))) > math.radians(20)):
                print(f'[위치] 후보 바뀜: ({o[0]:.2f}, {o[1]:.2f}) → ({e[0]:.2f}, {e[1]:.2f}) (가중치 {ws[b]:.2f}) → 레이스라인 다시 맞춤', flush=True)
                self.pub_jump.publish(Empty())
        self.best_lab = b
        near = ((np.hypot(self.p[:, 0] - e[0], self.p[:, 1] - e[1]) < 0.5)
                & (np.abs(wrap(self.p[:, 2] - e[2])) < math.radians(20)))
        if self.w[near].sum() > 0.995:
            self.n_one += 1
        else:
            self.n_one = 0
        if self.mode == 'track' and self.n_one >= 5:
            keep = near
            self.p, self.w = self.p[keep], self.w[keep] / self.w[keep].sum()
            idx = self.rng.choice(len(self.p), N_PART, p=self.w)        # 파티클 수 복원
            self.p = self.p[idx]
            self.w = np.full(N_PART, 1.0 / N_PART)
            self.lab = None
            self.hyps = []
            e = self.estimate()
            print(f'[위치] 후보 정리 → ({e[0]:.2f}, {e[1]:.2f}, {math.degrees(e[2]):.0f}°) 하나로 확정', flush=True)
            return None
        return m

    # ---------- 필터 ----------
    def motion(self, d):
        dx, dy, dth = d
        n = N_PART
        tr = math.hypot(dx, dy)
        sx = A_TRANS * tr + A_FLOOR[0]
        st = A_ROT * abs(dth) + 0.3 * A_TRANS * tr + A_FLOOR[2]
        ndx = dx + sx * self.rng.standard_normal(n)
        ndy = dy + (A_TRANS * tr * 0.5 + A_FLOOR[1]) * self.rng.standard_normal(n)
        ndth = dth + st * self.rng.standard_normal(n)
        c, s = np.cos(self.p[:, 2]), np.sin(self.p[:, 2])
        self.p[:, 0] += c * ndx - s * ndy
        self.p[:, 1] += s * ndx + c * ndy
        self.p[:, 2] = wrap(self.p[:, 2] + ndth)

    def measure(self, pts):
        """pts: 빔 끝점(base 좌표) B×2 → 파티클별 로그 우도."""
        c, s = np.cos(self.p[:, 2])[:, None], np.sin(self.p[:, 2])[:, None]
        X = self.p[:, 0:1] + c * pts[:, 0] - s * pts[:, 1]
        Y = self.p[:, 1:2] + s * pts[:, 0] + c * pts[:, 1]
        ix = ((X - self.ox) / self.res).astype(np.int32)
        iy = ((Y - self.oy) / self.res).astype(np.int32)
        inside = (ix >= 0) & (ix < self.W) & (iy >= 0) & (iy < self.H)
        d = np.full(X.shape, D_MAX, np.float32)
        d[inside] = self.dist[iy[inside], ix[inside]]
        lik = (1 - Z_RAND) * np.exp(-0.5 * (d / SIGMA) ** 2) + Z_RAND
        return np.log(lik).sum(1), (d < 2 * SIGMA).mean(1)

    def resample(self):
        n = N_PART
        pos = (self.rng.random() + np.arange(n)) / n
        idx = np.minimum(np.searchsorted(np.cumsum(self.w), pos), n - 1)
        self.p = self.p[idx]
        if self.lab is not None:
            self.lab = self.lab[idx]
        self.w = np.full(n, 1.0 / n)

    def estimate(self, m=None):
        p, w = (self.p, self.w) if m is None else (self.p[m], self.w[m])
        if w.sum() <= 0:
            p, w = self.p, self.w
        x, y = np.average(p[:, 0], weights=w), np.average(p[:, 1], weights=w)
        th = math.atan2(np.average(np.sin(p[:, 2]), weights=w), np.average(np.cos(p[:, 2]), weights=w))
        return np.array([x, y, th])

    # ---------- 스캔 처리 ----------
    def process(self):
        keep = []
        for m in self.pending:
            st = Time.from_msg(m.header.stamp)
            if self.lx is None:
                try:
                    t = self.buf.lookup_transform(self.fb, m.header.frame_id, Time())
                    self.lx = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
                except Exception:
                    keep.append(m)
                    continue
            t = None
            if self.buf.can_transform(self.fo, self.fb, st):
                t = self.buf.lookup_transform(self.fo, self.fb, st)
            else:
                # 실차 EKF TF(30 Hz)가 스캔 시각보다 늦게 오면 정확한 시각 TF가 없다 → 최신 TF가 0.2 s 이내면 사용
                try:
                    tl = self.buf.lookup_transform(self.fo, self.fb, Time())
                    if abs((Time.from_msg(tl.header.stamp) - st).nanoseconds) < 2e8:
                        t = tl
                except Exception:
                    pass
            if t is not None:
                self.step(m, (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)))
            elif (self.get_clock().now() - st).nanoseconds < 5e8:
                keep.append(m)
        self.pending = keep[-3:]

    def step(self, m, od):
        t0 = time.perf_counter()
        od = np.array(od)
        if self.mode == 'search':
            self.collect(m, od)
        if self.last_odom is None:
            self.last_odom = od
        lo = self.last_odom
        c, s = math.cos(lo[2]), math.sin(lo[2])
        dxw, dyw = od[0] - lo[0], od[1] - lo[1]
        d = (c * dxw + s * dyw, -s * dxw + c * dyw, math.atan2(math.sin(od[2] - lo[2]), math.cos(od[2] - lo[2])))
        if math.hypot(d[0], d[1]) > UPD_DIST or abs(d[2]) > UPD_ANG or self.nupd == 0:
            self.motion(d)
            a, r = scan_valid(m, self.prof)
            a, r, _ = drop_foreground(a, r)   # 지도에 없는 작은 물체(장애물·상대 차)가 자세를 끌어당기지 않게
            if r.size >= 10:
                sel = np.linspace(0, r.size - 1, min(N_BEAMS, r.size)).astype(int)
                lx, ly, lt = self.lx
                pts = np.stack([lx + r[sel] * np.cos(a[sel] + lt), ly + r[sel] * np.sin(a[sel] + lt)], 1)
                ll, hit = self.measure(pts)
                lw = np.log(self.w + 1e-300) + ll
                lw -= lw.max()
                self.w = np.exp(lw)
                self.w /= self.w.sum()
                self.score = float((hit * self.w).sum())
                if 1.0 / (self.w ** 2).sum() < N_PART / 2:
                    self.resample()
            self.last_odom = od
            self.nupd += 1
            self.cur_mask = self.prune()
            self.est = self.estimate(self.cur_mask)
            if self.mode == 'search' and self.lab is not None and self.hyps:
                # 출발 전 여러 후보: 정지 중 미세한 odom 흔들림으로 후보별 가중치가 바뀌어 발행 자세가 후보 사이를 오가면
                # 주행 노드가 레이스라인을 계속 다시 맞추며 계획을 버려 READY 가 안 뜸 → 출발 전에는 정지 탐색 1등 후보로 고정
                self.est = np.array(self.hyps[0])
            self.t_proc.append(time.perf_counter() - t0)
            self.check_lost()
            # map→odom = est ∘ odom⁻¹
            e = self.est
            yo = e[2] - od[2]
            cy, sy = math.cos(yo), math.sin(yo)
            self.m2o = (e[0] - (cy * od[0] - sy * od[1]), e[1] - (sy * od[0] + cy * od[1]), yo)
        self.publish(m.header.stamp)

    def spread(self):
        e = self.est
        m = getattr(self, 'cur_mask', None)
        p, w = (self.p, self.w) if m is None else (self.p[m], self.w[m])
        if w.sum() <= 0:
            p, w = self.p, self.w
        return float(np.sqrt(np.average((p[:, 0] - e[0]) ** 2 + (p[:, 1] - e[1]) ** 2, weights=w)))

    def check_lost(self):
        """경고만 한다(주행은 그대로): 손으로 옮김·충돌·큰 미끄러짐 뒤 위치가 틀어졌을 가능성."""
        now = time.monotonic()
        sd = self.spread()
        if self.score < LOST_SCORE or sd > LOST_SPREAD:
            if self.t_bad is None:
                self.t_bad = now
            if now - self.t_bad > LOST_SEC and now - self.t_warn > 3.0:
                self.t_warn = now
                self.get_logger().warn(f'위치 불확실 {now - self.t_bad:.0f} s: 점수 {self.score:.2f}, 퍼짐 {sd:.2f} m '
                                       f'→ 이상하면 정지 후 차를 출발 위치에 놓고 r Enter(재위치)')
        elif self.t_bad is not None:
            if self.t_warn > self.t_bad:
                self.get_logger().info(f'위치 회복: 점수 {self.score:.2f}, 퍼짐 {sd:.2f} m')
            self.t_bad = None

    def publish(self, stamp):
        if self.m2o is None or not (self.found or self.reloc_center is not None):   # 첫 확정 전에는 TF 안 냄
            return
        x, y, th = self.m2o
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id, t.child_frame_id = self.fm, self.fo
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.tfb.sendTransform(t)
        p = PoseWithCovarianceStamped()
        p.header.stamp, p.header.frame_id = stamp, self.fm
        e = self.est
        p.pose.pose.position.x, p.pose.pose.position.y = float(e[0]), float(e[1])
        p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(e[2] / 2), math.cos(e[2] / 2)
        m = getattr(self, 'cur_mask', None)
        P, Wt = (self.p, self.w) if m is None or self.w[m].sum() <= 0 else (self.p[m], self.w[m])
        cov = np.cov(P[:, :2].T, aweights=Wt)
        p.pose.covariance[0], p.pose.covariance[1], p.pose.covariance[6], p.pose.covariance[7] = cov[0, 0], cov[0, 1], cov[1, 0], cov[1, 1]
        p.pose.covariance[35] = float(np.average(wrap(P[:, 2] - e[2]) ** 2, weights=Wt))
        self.pub.publish(p)


def main():
    ap = add_args(argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter))
    ap.add_argument('--map', required=True)
    ap.add_argument('--init', nargs=3, type=float, default=None, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--sim', action='store_true')
    ap.add_argument('--search', action='store_true', help='출발 전 자동 위치 찾기(--init·_traj.csv 없으면 자동으로 켬)')
    ap.add_argument('--line', default=None, help='위치 찾기 후보용 레이스라인 csv(기본 NAME_raceline.csv)')
    ap.add_argument('--a-trans', type=float, default=None, help='움직임 잡음 비율(이동)')
    ap.add_argument('--a-rot', type=float, default=None, help='움직임 잡음 비율(회전)')
    a = ap.parse_args()
    global A_TRANS, A_ROT
    A_TRANS = a.a_trans if a.a_trans is not None else A_TRANS
    A_ROT = a.a_rot if a.a_rot is not None else A_ROT
    if a.init is None:
        tr = a.map[:-5] + '_traj.csv'
        if os.path.exists(tr):
            a.init = list(np.loadtxt(tr, delimiter=',', skiprows=1, ndmin=2)[-1])
        else:
            a.init, a.search = [0, 0, 0], True
    line = a.line or a.map[:-5] + '_raceline.csv'
    line = np.loadtxt(line, delimiter=',', skiprows=1) if os.path.exists(line) else None
    rclpy.init()
    n = Localizer(load_profile(a.robot, a.calib), a.map, a.init, a.sim, search=a.search, line=line)
    if a.search:
        print(f'[localizer] 자동 위치 찾기: 출발 신호 전까지 반복(후보 {"레이스라인 근처" if line is not None else "지도 전체"})', flush=True)
    print(f'[localizer] 지도 {a.map}, 초기 {tuple(round(v, 2) for v in a.init)}, 파티클 {N_PART}, 빔 {N_BEAMS}', flush=True)
    t_log = time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.01)
            n.process()
            n.maybe_search()
            if time.time() - t_log > 2.0 and n.found and n.mode == 'track':
                t_log = time.time()
                sd = float(np.sqrt(np.average((n.p[:, 0] - n.est[0]) ** 2 + (n.p[:, 1] - n.est[1]) ** 2, weights=n.w)))
                tp = 1000 * np.mean(n.t_proc[-20:]) if n.t_proc else 0
                print(f'  pose=({n.est[0]:.2f},{n.est[1]:.2f},{math.degrees(n.est[2]):.0f}°) 퍼짐 {sd:.3f} m '
                      f'점수 {n.score:.2f} 갱신 {n.nupd} 처리 {tp:.1f} ms', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

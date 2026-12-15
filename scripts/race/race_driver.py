#!/usr/bin/env python3
"""레이스라인 추종 + 장애물 회피 드라이버 (Nav2 불필요, /cmd_vel 직접 발행)

사용: python3 scripts/race/race_driver.py [--map MAP.yaml] [--line RACELINE.csv] [--init X Y YAW] [--go]
  인자 생략 시 maps/exam/map.yaml, map_raceline.csv, map_traj.csv (odom_mapper/raceline 기본 출력)
  --init : AMCL 모드(초기 pose 자동 발행). 없으면 odom 모드(map=odom)
  Ctrl+C : 정지 명령(속도 0) 발행 후 종료
  --go   : 엔터 대기 없이 바로 출발(테스트용)

구조
  로컬 플래너(10Hz): 레이스라인 기준 Frenet lattice(정거장 0.4m x 횡오프셋 0.08m) DP
    비용 = 레이스라인 이탈^2 + 횡변화^2 + 벽/장애물 근접 + 이전 계획과의 차이(좌우 떨림 방지)
    장애물 = /scan 점 중 정적맵 벽에서 떨어진 점(최근 3초 기억)
  제어(40Hz): pure pursuit(후륜축 기준) + 곡률/여유거리 기반 속도 프로파일
"""
import os
import sys
import math
import time
import argparse
import threading
import numpy as np
from scipy import ndimage
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

REAL = '--robot' in sys.argv              # 실차 모드(로봇 프로파일): 네트워크 설정은 셸 환경 그대로
if os.environ.get('RACE_REAL') != '1' and not REAL:     # 시뮬: localhost 전용(오프라인 통신, 남의 실차에 명령 안 나가게)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'  # 실차는 RACE_REAL=1 → 네트워크 사용
import rclpy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Path, Odometry, OccupancyGrid
from std_msgs.msg import Empty
from sensor_msgs.msg import LaserScan
import tf2_ros

sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from raceline import GridMap, curvature  # noqa: E402
import hybrid_astar  # noqa: E402
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', 'real'))
PROF = None             # 실차 모드 로봇 프로파일(--robot)

# 차량
WB = 0.24               # 휠베이스
REAR = 0.12             # base_link -> 후륜축 거리
K_MAX = 1.0 / 0.56      # 최대 곡률(조향 0.42rad)
TRACK_RATIO = 0.213 / (2 * 0.24)
# 속도
V_MAX = 1.0
A_LAT = 2.2             # 횡가속 한계(m/s^2)
A_ACC = 2.0
A_DEC = 1.8
V_MIN_CLR = 0.35        # 좁은 틈 통과 속도
# 플래너
DS_ST = 0.4             # 정거장 간격
N_ST = 18               # 정거장 수(7.2m)
OFFS = np.round(np.arange(-1.6, 1.6001, 0.08), 3)
DO_MAX = 0.28           # 정거장당 최대 횡변화
N_RIDGE = 6             # 정거장별 추가 노드(clearance 능선=틈 중앙) 수
# 차체(바퀴 포함 0.33x0.26)를 진행방향 5개 원(반경 0.1325)으로 근사
BODY_OFF = (-0.12, -0.06, 0.0, 0.06, 0.12)
SAFE = True             # 안전 우선: 여유 확대·감속 켬·움직이는 차 추월 금지(따라가기)·검사 실패 시 후진 안 함
SAFE_MARGIN = 0.075     # 안전 모드 기본 여유(차체 원 → 벽·장애물), 이전 0.0325
SAFE_TIGHT = 0.045      # 안전 모드 막혔을 때 빠듯한 여유, 이전 0.0095
HALF_W = 0.12           # 차 반폭(범퍼 포함). set_body 가 갱신
GUARD_M = 0.04          # 마지막 안전장치: 경로에서 반폭+이 거리 안의 라이다 점(벽 포함) 옆은 천천히(V_CREEP)
GUARD_STOP = 0.01       # 반폭+이 거리 안이면 닿음 → 그 앞에서 멈출 수 있게
V_CREEP = 0.3           # 아슬아슬한 곳(반폭+1~4 cm) 통과 속도
GUARD_LEN = 2.5         # 안전장치가 보는 경로 길이(m)
C_HARD = 0.2075         # 원 중심-장애물 최소거리(반경 0.1325 + SAFE_MARGIN)
C_TIGHT = 0.1775        # 막혔을 때만: 빠듯한 기준(반경 0.1325 + SAFE_TIGHT), 저속
V_TIGHT = 0.2           # 빠듯한 기준 경로 속도 상한
TIGHT_PAD = 1.6         # 빠듯한 구간 앞뒤 저속 여유(m)
V_BLOCKED = 0.5         # 앞이 막혀 보일 때 속도 상한
NO_SLOW = not SAFE      # 안전 모드: 여유 기반 감속·TIGHT 저속 켬(좁은 곳은 천천히)
C_START = 0.12          # 현재 위치 근처(첫 구간 앞부분)는 완화: 이미 가까워도 빠져나갈 경로 허용
DYN_RES = 0.025
STATIC_BIAS = 0.03      # 점유격자 셀중심 거리 -> 실제 벽면 거리 보정
RAW_MEM = 1.0           # 빠듯한 기준용 라이다 원점(벽 포함) 기억 시간(s)
RAW_RES = 0.01          # 라이다 실측 거리표 해상도(m)
RAW_HALF = 3.5          # 거리표 창 반폭(m): 계획 범위(7.2m) 중 빠듯한 구간 판정에 충분
RAW_UP = 0.02           # 빠듯한 기준: 벽 여유 = 라이다 실측거리, 단 [지도-0.03, 지도+0.02] 범위로 제한
C_SOFT = 0.30           # 벽 여유(레이스라인 자체가 0.30)
C_SOFT_OBS = 0.45       # 장애물 여유
W_OBS = 150.0
SHADOW = ()               # 그림자 확장 비활성(비스듬한 면의 그림자가 틈을 막음). 측면은 이동하며 누적 관측
W_DEV = 0.6
W_DO = 3.0
W_CLR = 40.0
W_HYST = 1.5
W_HEAD = 1.0
W_DO_TIGHT = 80.0
# 회피 방향 유지: 장애물 덩어리가 SIDE_COMMIT 안에 들어오면 그때 경로의 좌/우를 기록하고,
# 지나갈 때까지 반대쪽 노드에 W_SIDE 벌점(유한값 -> 정한 쪽이 막히면 바꿀 수 있음). 막판 방향 뒤집기 방지
SIDE_COMMIT = 5.5         # 라이다 장애물 인식 범위(OBS_RANGE)와 같음 = 보이자마자 방향 결정
W_SIDE = 30.0
# 장애물 인식
OBS_RANGE = 5.5
WALL_TOL = 0.22         # 정적맵 벽에서 이 이상 떨어진 스캔점 = 장애물
OBS_MEM = 3.0
LEARN = True            # 실차: 주행 중 조향 자동 보정(robot_profile.SteerLearner), --no-learn 으로 끔
ALIGN = True            # 출발 전 레이스라인을 차 위치·방향에 맞춤(출발 위치 아무 곳), --no-align 으로 끔
MANUAL_MODES = (3,)     # 실차 /limo_status control_mode 중 조종기 모드(SWB 가운데) 값 = E-stop.
                        # 실측: 0 대기, 1 코드 명령 중, 3 조종기(11-18·12-02). 바뀔 때마다 로그로 남김
LOC_HALF = 6.0          # 로컬 장애물 격자 반경(m)
USE_BLOB_PTS = False    # 지도 박스 셀을 장애물 점으로 추가(래스터 오차로 틈이 좁아져 기본 비활성, 회피는 라이다)
M2O_TAU = 2.0           # map->odom 평활 시정수(s)
LOC_TIMEOUT = 1.0       # 실차: map->odom 이 이만큼 안 오면 정지(s)
STOP_MARGIN = 0.35      # 막혔을 때 정지 여유(m)
REV_T = 0.9             # 복구 후진 시간(s)
MAN_TIME = 3.0          # Hybrid A* 탐색 시간 한도(s)
DEBUG = bool(__import__('os').environ.get('RACE_DEBUG'))
# 실차 전용(PROF 있을 때만, 2026-12-03): 시뮬/중간고사 동작은 그대로
BODY_FRONT = 0.27       # base_link → 차 앞면(범퍼 포함) 거리 + 0.04 (가상 장애물 위치). set_body 가 갱신
BODY_REAR = 0.27        # base_link → 차 뒷면 거리 + 0.04
SCAN_TF_LAG = 0.1       # 스캔 시각 TF 가 없으면 이 시간 이내 최신 TF 사용(실차 EKF TF 지연, 12-02 반응 지연 후보)
OBS_LAT_MAX = 2.1       # 레이스라인에서 옆으로 이보다 먼 점은 장애물에서 제외(횡후보 ±1.6 + 차체 + 여유 0.45 밖 = 계획에 무관)
# 움직이는 물체(상대 차) 인식 → 앞에 있으면 추월하지 않고 따라간다(가상 벽)
MOV_OLD = (0.3, 0.8)    # 비교할 과거 스캔 나이 범위(s)
MOV_MATCH_R = 0.08      # 과거 점과 이 거리 안이면 '그대로 있는 점'
MOV_FRAC = 0.3          # 덩어리 점 중 그대로 있는 비율이 이보다 작고
MOV_SHIFT = 0.12        # 덩어리 중심이 진행 방향으로 이만큼 이상 옮겨졌으면 움직이는 것
MOV_MIN_PTS = 4
MOV_MAX_EXT = 0.8       # 이보다 큰 덩어리는 차가 아님
MOV_STICKY = 20.0       # 한 번 움직인 것으로 확인된 물체는 이 시간 동안 멈춰 있어도 차로 취급(추월 금지)
MOV_GAP = 0.35          # 앞 차 뒷면에서 이만큼 앞에 가상 벽(+ STOP_MARGIN·차 앞면 → 차간 약 0.9 m 이상)
MOV_KEEP = 0.4          # 가상 벽·움직이는 점 유지 시간(s)
PERSIST_R = 0.06        # 가는 물체: 이웃이 적어도 직전 스캔 같은 자리(이 거리 이내)에 점이 있었으면 인정


def set_body(prof):
    """실차 프로파일(차 길이·폭 + 범퍼)로 차체 원 모델과 기준 거리를 다시 계산한다.
    차체 = base_link 기준 x ∈ [-L/2, L/2 + 범퍼앞], 반폭 W/2 + 범퍼옆 → 진행방향 원 5개로 덮는다.
    기준 거리: SAFE 면 C_HARD = 반경 +SAFE_MARGIN(7.5 cm), C_TIGHT +SAFE_TIGHT(4.5 cm). 아니면 형 기본 +0.0525(5 cm)/+0.0095, C_START -0.0125."""
    global BODY_OFF, C_HARD, C_TIGHT, C_START, BODY_FRONT, BODY_REAR, HALF_W
    v = prof['vehicle']
    L, W = float(v['length']), float(v['width'])
    xr = -L / 2
    xf = L / 2 + float(v.get('bumper_front', 0.0))
    hw = W / 2 + float(v.get('bumper_side', 0.0))
    HALF_W = hw
    n = 5
    s = (xf - xr) / n
    r = math.hypot(hw, s / 2)
    BODY_OFF = tuple(float(round(xr + s / 2 + s * i, 4)) for i in range(n))
    C_HARD = round(r + (SAFE_MARGIN if SAFE else 0.0525), 4)
    C_TIGHT = round(r + (SAFE_TIGHT if SAFE else 0.0095), 4)
    C_START = round(r - 0.0125, 4)
    BODY_FRONT = xf + 0.04
    BODY_REAR = -xr + 0.04
    return dict(BODY_OFF=BODY_OFF, r=round(r, 4), C_HARD=C_HARD, C_TIGHT=C_TIGHT, C_START=C_START)


def lite_wanted(lite, prof):
    """lite: True/False 또는 'auto'(= 로봇 프로파일 planner.lite, 없으면 False)."""
    if isinstance(lite, str):
        s = lite.strip().lower()
        if s in ('auto', ''):
            return bool(prof and prof.get('planner', {}).get('lite', False))
        return s in ('1', 'true', 'yes', 'on')
    return bool(lite)


def set_lite():
    global N_ST, N_RIDGE, OFFS
    N_ST, N_RIDGE = 12, 3
    OFFS = np.round(np.arange(-1.56, 1.5601, 0.12), 3)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def speed_profile(kap, ds, vlim, v0, v_end=None):
    v = np.minimum(vlim, np.sqrt(A_LAT / np.maximum(np.abs(kap), 1e-3)))
    # 좌회전 시 adapter가 우후륜 속도로 클램프 -> 중심속도 상한
    left = kap > 0
    v[left] = np.minimum(v[left], V_MAX / (1 + TRACK_RATIO * WB * kap[left]))
    if v_end is not None:
        v[-1] = min(v[-1], v_end)
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * A_DEC * ds))
    v[0] = min(v[0], max(v0, 0.0) + 0.5)
    for i in range(1, len(v)):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * A_ACC * ds))
    return v


class Race(Node):
    def __init__(self, a):
        super().__init__('race_driver', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=a.sim_time)])
        self.a = a
        self.line_lock = threading.Lock()
        # 지도의 독립 장애물(박스)은 벽이 아니라 '장애물 점'으로 취급: 정밀거리/장애물 여유 적용
        self.m = GridMap(a.map, np.loadtxt(a.traj, delimiter=',', skiprows=1)[:, :2] if a.traj else None,
                         drop_blobs=True, unknown_free=True)
        bm = self.m.blobs & ~ndimage.binary_erosion(self.m.blobs)
        rr, cc = np.nonzero(bm)
        self.blob_pts = self.m.xy(rr, cc) if len(rr) else np.zeros((0, 2))
        if len(self.blob_pts):
            self.get_logger().info(f'지도 장애물 셀 {len(self.blob_pts)}개(장애물로 처리)')
        self.set_line(np.loadtxt(a.line, delimiter=',', skiprows=1))
        self.get_logger().info(f'레이스라인 {self.L:.2f}m, 최대곡률 {np.abs(self.kap).max():.2f}')

        if a.odom:
            # odom 모드: map = odom 항등 static TF (RViz 의 map 고정 프레임에서 경로/차량 화살표 표시용)
            self.stf = tf2_ros.StaticTransformBroadcaster(self)
            st = TransformStamped()
            st.header.frame_id = 'map'
            st.child_frame_id = 'odom'
            st.transform.rotation.w = 1.0
            self.stf.sendTransform(st)
        cg_ctrl = MutuallyExclusiveCallbackGroup()
        cg_sens = MutuallyExclusiveCallbackGroup()
        cg_plan = MutuallyExclusiveCallbackGroup()
        if PROF is not None:            # 실차: 로봇에 맞는 명령(LIMO1 Twist /cmd_vel, Pro AckermannDrive /limo/ack_cmd)
            from robot_profile import CmdSender
            self.pub = CmdAdapter(CmdSender(self, PROF))
            if LEARN:                   # 주행 중 조향 자동 보정(로봇마다 다른 배율·0점)
                self.pub.s.enable_learning(self, lambda: self.v_meas, log=lambda s: print(s, flush=True),
                                           group=MutuallyExclusiveCallbackGroup())
        else:
            self.pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.pub_path = self.create_publisher(Path, '/race/local_path', 1)
        qtl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub_line = self.create_publisher(Path, '/race/raceline', qtl)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        T = PROF['topics'] if PROF is not None else {'scan': '/scan', 'odom': '/odom'}
        self.create_subscription(LaserScan, T['scan'], self.on_scan, qos_profile_sensor_data, callback_group=cg_sens)
        self.create_subscription(Odometry, T['odom'], self.on_odom, 10, callback_group=cg_ctrl)
        # 출발 신호(/race/go): python3 scripts/race/go.py 또는 ros2 topic pub --once /race/go std_msgs/msg/Empty
        self.create_subscription(Empty, '/race/go', self.on_go, 10, callback_group=cg_ctrl)
        self.setup_status(cg_ctrl, announce=True)
        self.pub_line.publish(self.to_path(self.R[::4]))
        # 불러온 지도를 /map 으로 발행(저장된 지도로 시작할 때 RViz 에 지도 표시. 매퍼가 없을 때만 의미)
        self.pub_map = self.create_publisher(OccupancyGrid, '/map', qtl)
        self.pub_map.publish(self.map_msg(a.map))

        self.v_meas = 0.0
        self.m2o = None
        self.t_m2o = 0.0
        self.man = None            # Hybrid A* 탈출 기동 상태
        self.blocked_t = None
        self.obs = []              # (t, Nx2 points in map)
        self.init_moving()
        self.virt = []             # (만료 t, Nx2) 막혀서 못 움직인 쪽 가상 장애물(붙은 물체는 라이다 최소거리 안이라 안 보임)
        self.idx = None            # 레이스라인 진행 인덱스
        self.plan = None           # dict(P, v, s_abs, o)
        self.prev_o = None         # (s_abs array, o array)
        self.sides = []            # 회피 방향 유지: dict(s0, s1, dc, side) (s = 레이스라인 진행거리)
        self.obs_P = np.zeros((0, 2))
        self.go = a.go
        self.t_go = None
        self.lap_t0 = None
        self.laps = 0
        self.last_idx_for_lap = None
        self.stuck_t = None
        self.recover_until = 0.0
        self.recover_steer = 0.0
        self.stat = {}
        self.raw = []              # (t, Nx2) 벽 포함 라이다 점
        self.raw_dt = None
        self.tight_static = False
        self.t_log = 0.0
        # 플래너(느릴 수 있음)와 제어(40Hz)를 다른 스레드에서 -> 계획 중에도 조향 갱신 유지
        self.create_timer(0.1, self.plan_step, callback_group=cg_plan)
        self.create_timer(0.025, self.control_step, callback_group=cg_ctrl)
        # TF 전용 스레드는 노드의 다른 콜백(/scan 등)도 돌리므로, 상태 변수를 모두 만든 뒤 마지막에 시작
        # (먼저 시작하면 초기화 도중 도착한 스캔이 on_scan 에서 AttributeError -> TF 스레드 종료)
        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self, spin_thread=True)   # TF 는 전용 스레드

    # ---------- 레이스라인 ----------
    def set_line(self, R):
        """레이스라인 점(N×2) → 주기 스플라인, 0.05 m 간격. R0 = 원본 점(출발 정렬은 항상 원본에서)"""
        if not hasattr(self, 'R0'):
            self.R0 = np.asarray(R, float)
        Q = np.vstack([R, R[:1]])
        s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(Q, axis=0).T))])
        self.L = s[-1]
        self.cs = CubicSpline(s, Q, bc_type='periodic')
        self.ds = 0.05
        self.s = np.arange(0, self.L, self.ds)
        self.R = self.cs(self.s)
        d1 = self.cs(self.s, 1)
        self.T = d1 / np.hypot(d1[:, 0], d1[:, 1])[:, None]
        self.N = np.stack([-self.T[:, 1], self.T[:, 0]], 1)
        self.kap = curvature(self.R)
        self.n = len(self.s)

    def align_line(self, x, y, yaw, force=False):
        """출발 전: 레이스라인 0번 = 차에서 가장 가까운 점, 진행 방향 = 차가 바라보는 방향(반대면 뒤집음).
        출발 위치는 상대가 정하고 차는 주행 방향으로 놓인다 → 엔터 순간 바로 그 자리에서 출발.
        계획 스레드에서 출발 전에만 호출(차가 0.1 m / 10° 이상 움직였을 때만 다시 맞춤)."""
        la = getattr(self, 'aligned_at', None)
        if not force and la is not None and math.hypot(x - la[0], y - la[1]) < 0.1 \
                and abs(math.atan2(math.sin(yaw - la[2]), math.cos(yaw - la[2]))) < math.radians(10):
            return False
        R = self.R0
        i = int(np.argmin(np.hypot(R[:, 0] - x, R[:, 1] - y)))
        t = R[(i + 1) % len(R)] - R[i - 1]
        rev = abs(math.atan2(math.sin(yaw - math.atan2(t[1], t[0])), math.cos(yaw - math.atan2(t[1], t[0])))) > math.pi / 2
        # 출발한 뒤(SWB 정지 후 다시 놓기·위치 후보 바뀜으로 다시 맞출 때)는 처음 출발 방향을 유지(역주행 방지).
        # 차가 반대를 보고 놓였으면 레이스라인 방향은 그대로 두고 차가 돌아서 간다.
        if self.go:
            if getattr(self, 'go_rev', None) is None:
                self.go_rev = bool(getattr(self, 'aligned_rev', False))
            if rev != self.go_rev:
                print('[방향] 차가 처음 출발 방향과 반대로 놓임 → 처음 방향 유지(역주행 안 함)', flush=True)
            rev = self.go_rev
        if rev:
            R = R[::-1]
            i = len(R) - 1 - i
        R = np.roll(R, -i, 0)
        with self.line_lock:
            self.set_line(R)
            self.idx = None
            self.plan = None
            self.prev_o = None
            self.sides = []
            self.last_idx_for_lap = None
            if hasattr(self, 'rkdt'):
                del self.rkdt
            self.aligned_at = (x, y, yaw)
        if la is None or rev != getattr(self, 'aligned_rev', False):
            print(f'레이스라인 출발 정렬: ({x:.2f}, {y:.2f}) {"역방향(뒤집음)" if rev else "정방향"}', flush=True)
        self.aligned_rev = rev
        self.on_line_aligned(R)
        return True

    def on_line_aligned(self, R):
        if hasattr(self, 'pub_line'):
            self.pub_line.publish(self.to_path(self.R[::4]))

    # ---------- 유틸 ----------
    @staticmethod
    def map_msg(yml):
        import yaml
        from PIL import Image
        y = yaml.safe_load(open(yml))
        p = y['image'] if os.path.isabs(y['image']) else os.path.join(os.path.dirname(os.path.abspath(yml)), y['image'])
        img = np.array(Image.open(p).convert('L'))[::-1]          # 아래쪽 행이 원점
        g = np.full(img.shape, -1, np.int8)
        g[img >= 250] = 0
        g[img <= 50] = 100
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution = float(y['resolution'])
        m.info.height, m.info.width = img.shape
        m.info.origin.position.x, m.info.origin.position.y = float(y['origin'][0]), float(y['origin'][1])
        m.info.origin.orientation.w = 1.0
        m.data = g.ravel().tolist()
        return m

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def to_path(self, P):
        msg = Path()
        msg.header.frame_id = 'map'
        for x, y in P:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg

    # map->odom(AMCL 보정)을 저역통과 필터로 평활: AMCL 순간 떨림 제거, 느린 드리프트는 추종
    def update_m2o(self):
        if self.a.odom:                 # odom 지도 모드: map = odom (AMCL 없음)
            self.m2o = np.zeros(3)
            return
        try:
            t = self.tfb.lookup_transform('map', 'odom', Time())
        except Exception:
            return
        self.m2o_stamp = Time.from_msg(t.header.stamp).nanoseconds * 1e-9
        tr = t.transform
        z = np.array([tr.translation.x, tr.translation.y, yaw_of(tr.rotation)])
        tn = self.now()
        if (self.m2o is None or np.hypot(*(z[:2] - self.m2o[:2])) > 0.5
                or abs(math.atan2(math.sin(z[2] - self.m2o[2]), math.cos(z[2] - self.m2o[2]))) > 0.3):
            self.m2o = z                # 큰 변화(재위치·위치 후보 바뀜)는 평활하지 않고 바로
        else:
            tau = M2O_TAU if self.go else 0.3
            a = 1.0 - math.exp(-max(tn - self.t_m2o, 0.0) / tau)
            dth = math.atan2(math.sin(z[2] - self.m2o[2]), math.cos(z[2] - self.m2o[2]))
            self.m2o = self.m2o + a * np.array([z[0] - self.m2o[0], z[1] - self.m2o[1], dth])
        self.t_m2o = tn

    def to_map(self, x, y, th):
        mx, my, mth = self.m2o
        c, s_ = math.cos(mth), math.sin(mth)
        return mx + c * x - s_ * y, my + s_ * x + c * y, th + mth

    def pose(self):
        if self.m2o is None:
            return None
        try:
            t = self.tfb.lookup_transform('odom', 'base_link', Time())
        except Exception:
            return None
        tr = t.transform
        return self.to_map(tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def send_initialpose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        c = [0.0] * 36
        c[0] = c[7] = 0.02 ** 2
        c[35] = 0.03 ** 2
        msg.pose.covariance = c
        self.pub_init.publish(msg)

    # ---------- E-stop(조종기 SWB) 일시정지·재출발 ----------
    def setup_status(self, group, announce):
        """실차: /limo_status 의 control_mode 로 조종기 모드(SWB 가운데 = E-stop) 감지.
        멈춘 동안 '명령했는데 안 움직임'을 막힘으로 오판해 탈출 기동·후진을 쌓아 두면 SWB 를 올리는 순간 그 기동부터 나감
        → 일시정지 동안 막힘 판단·기동·가상 장애물을 지우고, localizer 에 재위치(현재 위치 반경 1 m) 요청.
        SWB 를 다시 올리면(조종기 모드 해제) 엔터 없이 바로 재출발. announce: 재위치·출발 알림을 보낼 노드(하나만)"""
        self.paused = False
        self.cmode = None
        if PROF is None:
            return
        self.create_subscription(Empty, '/race/loc_jump', self.on_loc_jump, 10, callback_group=group)
        try:
            from limo_msgs.msg import LimoStatus
        except ImportError:
            print('[상태] limo_msgs 없음 → SWB 일시정지 감지 끔', flush=True)
            return
        self.create_subscription(LimoStatus, PROF['topics'].get('status', '/limo_status'), self.on_status, 10,
                                 callback_group=group)
        if announce:
            self.pub_reloc = self.create_publisher(Empty, '/race/relocalize', 1)
            self.pub_resume = self.create_publisher(Empty, '/race/go', 1)
            from std_msgs.msg import Bool
            self.loc_ok = True
            self.create_subscription(Bool, '/race/loc_ok', self.on_loc_ok, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
                callback_group=group)

    def on_loc_jump(self, _):
        self.realign_req = True         # 계획 스레드가 처리
        self.accept_line = True         # ROS2 controller: 출발 뒤라도 다시 맞춘 레이스라인(/race/line_aligned) 한 번 받음

    def on_loc_ok(self, m):
        self.loc_ok = bool(m.data)
        if self.loc_ok and self.paused and self.cmode is not None and self.cmode not in MANUAL_MODES:
            self.resume()               # SWB 는 이미 올라가 있었고 재위치가 이제 확정
    def on_status(self, m):
        cm = int(m.control_mode)
        if cm != self.cmode:
            print(f'[상태] control_mode {self.cmode} → {cm}{" (조종기)" if cm in MANUAL_MODES else ""}', flush=True)
            self.cmode = cm
        if cm in MANUAL_MODES:
            if self.go and not self.paused:
                self.pause()
        elif self.paused:
            self.resume()

    def clear_recovery(self):
        self.man = None
        self.stuck_t = None
        self.recover_until = 0.0
        self.virt = []
        self.blocked_t = None
        self.plan = None
        self.prev_o = None
        self.sides = []
        for k, v in (('hold_until', 0.0), ('stalled', False)):      # ROS2 controller 전용 상태
            if hasattr(self, k):
                setattr(self, k, v)

    def pause(self):
        self.paused = True
        self.clear_recovery()
        if hasattr(self, 'pub_reloc'):
            self.pub_reloc.publish(Empty())
        print('[정지] 조종기 모드(SWB) → 일시정지, 위치 다시 찾는 중. SWB 올리면 재출발', flush=True)

    def resume(self):
        if not getattr(self, 'loc_ok', True):
            if not getattr(self, 'wait_note', False):
                print('[재출발 대기] 위치 확정 전 → 확정되면 바로 출발 (오래 걸리면 RViz 2D Pose Estimate)', flush=True)
                self.wait_note = True
            return
        self.wait_note = False
        self.clear_recovery()
        self.paused = False
        if hasattr(self, 'pub_resume'):
            self.pub_resume.publish(Empty())          # localizer: 재위치 → 추적
        print('[재출발] 조종기 모드 해제', flush=True)

    # ---------- 센서 ----------
    def on_go(self, _):
        if not self.go:
            self.go = True

    def on_odom(self, m):
        if PROF is not None:            # Pro 드라이버 odom 버그 역산 + 바퀴 배율 보정
            from rt_common import odom_speed
            self.v_meas = odom_speed(m) * float(PROF['calib'].get('odom_scale', 1.0))
        else:
            self.v_meas = m.twist.twist.linear.x

    def on_scan(self, sc):
        if self.m2o is None:
            return
        try:
            # 스캔 시점의 정확한 pose 만 사용(없으면 버림: 오래된 pose 로 변환하면 장애물이 번짐)
            t = self.tfb.lookup_transform('odom', sc.header.frame_id, Time.from_msg(sc.header.stamp),
                                          timeout=Duration(seconds=0.05))
        except Exception:
            if PROF is None:
                return
            # 실차: EKF TF(30 Hz)가 스캔보다 늦게 오면 스캔을 다 버리게 됨 → SCAN_TF_LAG 이내 최신 TF 사용
            try:
                t = self.tfb.lookup_transform('odom', sc.header.frame_id, Time())
            except Exception:
                return
            ts = sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9
            tt = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            if abs(ts - tt) > SCAN_TF_LAG:
                return
            self.n_tf_fb = getattr(self, 'n_tf_fb', 0) + 1
        tr = t.transform
        lx, ly, lyaw = self.to_map(tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        if PROF is not None:            # 실차: 0·inf·범위 밖·자기 차체 점 제거
            from robot_profile import scan_valid
            ang, r = scan_valid(sc, PROF)
            ok = r < OBS_RANGE
        else:
            r = np.asarray(sc.ranges, dtype=float)
            ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
            ok = np.isfinite(r) & (r > max(sc.range_min, 0.12)) & (r < OBS_RANGE)
        r, ang = r[ok], ang[ok]
        P = np.stack([lx + r * np.cos(ang + lyaw), ly + r * np.sin(ang + lyaw)], 1)
        if len(P) == 0:
            return
        tnow = self.now()
        self.raw.append((tnow, P))
        self.raw = [o for o in self.raw if tnow - o[0] < RAW_MEM]
        c = self.m.clear(P)
        keep = c > WALL_TOL
        P, r, ang = P[keep], r[keep], ang[keep]
        if PROF is not None and len(P):
            # 실차: 레이스라인에서 옆으로 먼 점(트랙 밖 사람·가구) 제외 → 점 수·계획 시간·치우침 감소
            if getattr(self, '_rl_id', None) is not id(self.R):
                self._rl_tree = cKDTree(self.R)
                self._rl_id = id(self.R)
            dl = self._rl_tree.query(P, k=1)[0]
            k = dl < OBS_LAT_MAX
            P, r, ang = P[k], r[k], ang[k]
        if PROF is not None:
            # 실차: 이웃이 적은 점(1 m 밖 2 cm 기둥 = 1~2점)도 직전 스캔 같은 자리에 점이 있었으면 인정(잡음은 한 번만 나타남)
            cand = P
            if len(P):
                D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
                k = (D < 0.15).sum(1) >= 3
                prev = getattr(self, '_prev_cand', None)
                if prev is not None and len(prev) and not k.all():
                    k[~k] = cKDTree(prev).query(P[~k], k=1)[0] < PERSIST_R
                P, r, ang = P[k], r[k], ang[k]
            self._prev_cand = cand
        elif len(P) >= 3:
            # 고립 잡음점 제거: 주변 0.15m 내 이웃 2개 이상
            D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
            k = (D < 0.15).sum(1) >= 3
            P, r, ang = P[k], r[k], ang[k]
            # 그림자 확장: 레이 방향으로 뒤쪽 점 추가(정적맵 free 인 곳만)
            # 클러스터 가장자리 레이(각도 끊김/거리 점프 주변 3개)는 제외 -> 틈을 메우지 않음
            brk = np.concatenate([[True], (np.diff(ang) > 2.5 * sc.angle_increment) | (np.abs(np.diff(r)) > 0.08), [True]])
            bi = np.where(brk)[0]
            inner = np.ones(len(P), bool)
            for b in bi:
                inner[max(b - 3, 0):b + 3] = False
            ext = [P]
            for e in SHADOW:
                Q = np.stack([lx + (r + e) * np.cos(ang + lyaw), ly + (r + e) * np.sin(ang + lyaw)], 1)[inner]
                ext.append(Q[self.m.clear(Q) > 0.05])
            P = np.vstack(ext)
        else:
            P = P[:0]
        tnow = self.now()
        if DEBUG and int(tnow) % 3 == 0 and len(P):
            np.save(f'.sim_tmp/obsd_{int(tnow)}.npy', np.vstack([[lx, ly], P]))
        P = self.split_moving(P, tnow)
        self.obs.append((tnow, P))
        self.obs = [o for o in self.obs if tnow - o[0] < OBS_MEM]

    # ---------- 움직이는 물체(상대 차) ----------
    def init_moving(self):
        """움직이는 차 인식 상태. ROS2 local_planner 는 Race.__init__ 을 안 부르므로 거기서도 호출한다."""
        self.cand_hist = []        # (t, Nx2) 움직임 판정용 최근 장애물 후보점
        self.mov_tracks = []       # [t, 중심, 확인됨, 마지막으로 움직인 t]
        self.mov_pts = (-99.0, np.zeros((0, 2)))
        self.mov_bar = (-99.0, np.zeros((0, 2)))
        self.mov_block_t = -99.0

    def _ensure_moving(self):
        if not hasattr(self, 'cand_hist'):
            self.init_moving()

    def split_moving(self, P, tnow):
        """P(정적맵 밖 장애물 점) → 멈춘 점만 반환. 움직이는 덩어리는 3 s 기억에서 빼고(꼬리 방지),
        레이스라인 앞쪽에 있으면 그 뒤에 트랙 폭 전체 가상 벽 → 추월하지 않고 따라간다."""
        self._ensure_moving()
        hist = self.cand_hist
        self.cand_hist = [h for h in hist if tnow - h[0] < MOV_OLD[1]] + [(tnow, P)]
        if not SAFE or len(P) < MOV_MIN_PTS or getattr(self, "R", None) is None or getattr(self, "T", None) is None:
            return P
        old = [h[1] for h in hist if MOV_OLD[0] <= tnow - h[0] < MOV_OLD[1] and len(h[1])]
        if not old:
            return P
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        O = np.vstack(old)
        ot = cKDTree(O)
        n = len(P)
        pr = cKDTree(P).query_pairs(0.12, output_type='ndarray')
        A = coo_matrix((np.ones(len(pr)), (pr[:, 0], pr[:, 1])), shape=(n, n)) if len(pr) else coo_matrix((n, n))
        nc, lab = connected_components(A, directed=False)
        dm = ot.query(P, k=1)[0]
        if getattr(self, '_rl_id', None) is not id(self.R):
            self._rl_tree = cKDTree(self.R)
            self._rl_id = id(self.R)
        self.mov_tracks = [t for t in self.mov_tracks if tnow - t[3] < MOV_STICKY]
        mov = np.zeros(n, bool)
        ahead = []
        for c in range(nc):
            k = lab == c
            if k.sum() < MOV_MIN_PTS:
                continue
            Q = P[k]
            if math.hypot(*(Q.max(0) - Q.min(0))) > MOV_MAX_EXT:
                continue
            cen = Q.mean(0)
            near = ot.query_ball_point(cen, 0.6)
            moving_now = False
            if near and (dm[k] < MOV_MATCH_R).mean() < MOV_FRAC:
                sh = cen - O[near].mean(0)
                j = int(self._rl_tree.query(cen, k=1)[1])
                if float(sh @ self.T[j]) > MOV_SHIFT:          # 트랙 진행 방향으로 옮겨감 = 달리는 차
                    moving_now = True
            tr = None
            for t in self.mov_tracks:
                if math.hypot(*(cen - t[1])) < 0.6:
                    tr = t
                    break
            if moving_now:
                if tr is None:
                    self.mov_tracks.append([tnow, cen, False, tnow])
                    continue                                    # 한 번만으로는 판정하지 않음(가림 등 오인 방지)
                tr[2] = True
                tr[3] = tnow
            if tr is None or not tr[2]:
                continue
            tr[0], tr[1] = tnow, cen                            # 확인된 차: 멈춰 있어도 MOV_STICKY 동안 계속 차로 취급
            mov |= k
            if self.idx is not None:
                jj = self._rl_tree.query(Q, k=1)[1]
                s = ((jj - self.idx) % self.n) * self.ds
                s = s[s < 0.75 * self.n * self.ds]              # 한 바퀴의 뒤쪽 = 내 뒤
                if len(s) and s.min() > 0.25:                   # 내 앞(옆에 나란히 있으면 일반 장애물로 피함)
                    ahead.append(float(s.min()))
        if mov.any():
            self.mov_pts = (tnow, P[mov])
        if ahead and self.idx is not None:
            sb = max(min(ahead) - MOV_GAP, self.ds)
            kb = (self.idx + int(round(sb / self.ds))) % self.n
            offs = np.arange(-1.7, 1.7001, 0.03)
            B = self.R[kb] + offs[:, None] * self.N[kb]
            B = B[self.m.clear(B) > 0.02]
            if len(B):
                self.mov_bar = (tnow, B)
                self.mov_block_t = tnow
                if tnow - getattr(self, '_t_follow_log', -99.0) > 2.0:
                    self._t_follow_log = tnow
                    print(f'[따라가기] 앞 차 {min(ahead):.2f} m → 추월 안 함, 거리 유지', flush=True)
        return P[~mov]

    def guard(self, P, v):
        """마지막 안전장치(지도와 무관): 가장 최근 라이다 점(벽 포함) 중 앞으로 갈 경로에서 반폭+GUARD_M 안에 들어오는 점이 있으면
        그 점 앞(차 앞면 + 5 cm)에서 멈출 수 있는 속도로 제한. 지도 오차·늦게 본 장애물·갑자기 선 앞 차 대비."""
        if not self.raw or len(P) < 2:
            return v
        Q = self.raw[-1][1]
        if self.now() - self.raw[-1][0] > 0.5 or not len(Q):
            return v
        S = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        n = int(np.searchsorted(S, GUARD_LEN)) + 1
        Pn, Sn = P[:n], S[:n]
        near = np.hypot(Q[:, 0] - P[0, 0], Q[:, 1] - P[0, 1]) < GUARD_LEN + 0.5
        if not near.any():
            return v
        d, j = cKDTree(Pn).query(Q[near], k=1)
        ahead = Sn[j] > 0.02
        stop = (d < HALF_W + GUARD_STOP) & ahead
        soft = (d < HALF_W + GUARD_M) & ahead
        if not soft.any():
            return v
        v2 = v.copy()
        msg = ''
        if soft.any():
            s_soft = float(Sn[j[soft]].max())                    # 아슬아슬한 구간 끝까지 천천히
            v2[S <= s_soft + 0.3] = np.minimum(v2[S <= s_soft + 0.3], V_CREEP)
            msg = f'아슬아슬(경로에서 {float(d[soft].min()):.2f} m) → 천천히'
        if stop.any():
            s_obs = float(Sn[j[stop]].min())
            room = s_obs - BODY_FRONT - 0.05 - S
            v2 = np.minimum(v2, np.sqrt(2 * A_DEC * np.maximum(room, 0.0)))
            msg = f'닿을 위치 {s_obs:.2f} m 앞(경로에서 {float(d[stop].min()):.2f} m) → 정지, 그 점을 장애물로 등록해 비켜 가는 길 탐색'
            self.virt.append((self.now() + 5.0, Q[near][stop]))     # 지도엔 없지만 실제로 있는 벽·물체 → 다음 계획이 피해 감
        # 가속 한계로 앞 구간 감속에 맞춰 부드럽게(뒤에서 앞으로)
        for k in range(len(v2) - 2, -1, -1):
            ds = S[k + 1] - S[k]
            v2[k] = min(v2[k], math.sqrt(v2[k + 1] ** 2 + 2 * A_DEC * ds))
        if v2[0] < v[0] - 0.05 and self.now() - getattr(self, '_t_guard_log', -99.0) > 2.0:
            self._t_guard_log = self.now()
            print(f'[안전장치] {msg} {v[0]:.2f}→{v2[0]:.2f}', flush=True)
        return v2

    def following(self):
        self._ensure_moving()
        return SAFE and self.now() - self.mov_block_t < 1.5

    # ---------- 레이스라인 투영 ----------
    def project(self, x, y):
        if self.idx is None:
            cand = np.arange(self.n)
        else:
            cand = (self.idx + np.arange(-40, 120)) % self.n
        d = np.hypot(self.R[cand, 0] - x, self.R[cand, 1] - y)
        i = int(cand[np.argmin(d)])
        dx, dy = x - self.R[i, 0], y - self.R[i, 1]
        o = dx * self.N[i, 0] + dy * self.N[i, 1]
        return i, o

    # ---------- 로컬 장애물 clearance ----------
    def build_raw(self, x, y):
        """벽 포함 라이다 점 -> 1cm 격자 거리표(창 ±RAW_HALF). KD-tree 반복 질의보다 훨씬 빠름"""
        pts = [p for _, p in self.raw if len(p)]
        self.raw_dt = None
        if not pts:
            return
        P = np.vstack(pts)
        n = int(2 * RAW_HALF / RAW_RES)
        self.raw_origin = (x - RAW_HALF, y - RAW_HALF)
        ix = ((P[:, 0] - self.raw_origin[0]) / RAW_RES).astype(int)
        iy = ((P[:, 1] - self.raw_origin[1]) / RAW_RES).astype(int)
        k = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        if not k.any():
            return
        g = np.ones((n, n), bool)
        g[iy[k], ix[k]] = False
        self.raw_dt = ndimage.distance_transform_edt(g) * RAW_RES

    def build_dyn(self, x, y):
        pts = [p for _, p in self.obs if len(p)]
        tv = self.now()
        self.virt = [v for v in self.virt if v[0] > tv]
        pts += [v[1] for v in self.virt]
        self._ensure_moving()
        for tm, q in (self.mov_pts, self.mov_bar):
            if tv - tm < MOV_KEEP and len(q):
                pts.append(q)
        if USE_BLOB_PTS and len(self.blob_pts):
            bp = self.blob_pts
            near = (np.abs(bp[:, 0] - x) < LOC_HALF) & (np.abs(bp[:, 1] - y) < LOC_HALF)
            if near.any():
                pts.append(bp[near])
        res = DYN_RES
        n = int(2 * LOC_HALF / res)
        self.dyn_origin = (x - LOC_HALF, y - LOC_HALF)
        if not pts:
            self.dyn = None
            self.obs_P = np.zeros((0, 2))
            return 0
        P = np.vstack(pts)
        ix = ((P[:, 0] - self.dyn_origin[0]) / res).astype(int)
        iy = ((P[:, 1] - self.dyn_origin[1]) / res).astype(int)
        k = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        if not k.any():
            self.dyn = None
            self.obs_P = np.zeros((0, 2))
            return 0
        g = np.ones((n, n), bool)
        g[iy[k], ix[k]] = False
        self.dyn = ndimage.distance_transform_edt(g) * res
        # 가까운 거리는 실제 점까지 정확히(KD-tree), 1cm 격자로 중복 제거
        Pk = np.unique(np.round(P[k] / 0.01).astype(np.int64), axis=0) * 0.01
        self.kdt = cKDTree(Pk)
        self.obs_P = Pk
        return int(k.sum())

    def clear2(self, P):
        """(정적맵 clearance, 장애물 clearance)"""
        cm = self.m.clear(P)
        c = cm - STATIC_BIAS
        if self.tight_static and self.raw_dt is not None:
            # 빠듯한 기준: 지도 래스터 오차(박스-벽 게이트에서 ~0.02 좁게 잡힘) 대신 라이다 실측 거리
            nr = cm < 0.30
            if nr.any():
                Q = P[nr]
                ox, oy = self.raw_origin
                dr = ndimage.map_coordinates(self.raw_dt, [(Q[:, 1] - oy) / RAW_RES, (Q[:, 0] - ox) / RAW_RES],
                                             order=1, mode='constant', cval=9.0)
                seen = dr < cm[nr] + 0.05          # 라이다가 그 벽면을 실제로 본 경우만(안 보이면 지도값 유지)
                c[nr] = np.where(seen, np.clip(dr, cm[nr] - STATIC_BIAS, cm[nr] + RAW_UP), cm[nr] - STATIC_BIAS)
        if self.dyn is None:
            return c, np.full(len(P), LOC_HALF)
        res = DYN_RES
        ox, oy = self.dyn_origin
        d = ndimage.map_coordinates(self.dyn, [(P[:, 1] - oy) / res, (P[:, 0] - ox) / res],
                                    order=1, mode='constant', cval=LOC_HALF)
        near = d < 0.3
        if near.any():
            d[near] = self.kdt.query(P[near], k=1, workers=-1)[0]
        return c, d

    def clear(self, P):
        c, d = self.clear2(P)
        return np.minimum(c, d)

    @staticmethod
    def penalty(cs, cd):
        return (W_CLR * np.maximum(0, C_SOFT - cs) ** 2 + W_OBS * np.maximum(0, C_SOFT_OBS - cd) ** 2)

    def body_clear(self, P, H):
        """P(...,2) 위치, H(...) 진행방향 -> 차체 3원 중 최소 clearance"""
        sh = P.shape[:-1]
        P = P.reshape(-1, 2)
        H = np.broadcast_to(H, sh).reshape(-1)
        cs = cd = None
        for d in BODY_OFF:
            Q = P + d * np.stack([np.cos(H), np.sin(H)], 1)
            a, b = self.clear2(Q)
            cs = a if cs is None else np.minimum(cs, a)
            cd = b if cd is None else np.minimum(cd, b)
        return cs.reshape(sh), cd.reshape(sh)

    # ---------- 플래너 ----------
    def lattice(self, x, y, yaw, i0, o0, c_hard):
        """레이스라인 Frenet lattice DP. 반환 (kk, o_seq, Pn, ist) kk=-1 이면 첫 정거장도 불가"""
        th_ref = math.atan2(self.T[i0, 1], self.T[i0, 0])
        he = math.atan2(math.sin(yaw - th_ref), math.cos(yaw - th_ref))
        step = int(round(DS_ST / self.ds))
        ist = (i0 + step * np.arange(1, N_ST + 1)) % self.n
        Rk = self.R[ist]
        Nk = self.N[ist]
        OFFk = self.station_offsets(Rk, Nk, c_hard)                          # (K,J)
        J = OFFk.shape[1]
        nodes = Rk[:, None, :] + Nk[:, None, :] * OFFk[:, :, None]          # (K,J,2)
        if self.prev_o is not None:                                          # 이전 계획(hysteresis)
            ps, po = self.prev_o
            rel = ((ist - ps[0]) % self.n)
            prev_at = np.interp(rel, (ps - ps[0]) % self.n, po, right=np.nan)
        else:
            prev_at = np.full(N_ST, np.nan)
        INF = 1e9
        back = np.zeros((N_ST, J), int)
        # 첫 구간: 현재 위치 -> 정거장1 (출발 직후 구간은 기준 완화: 이미 가까워도 빠져나가는 경로 허용)
        start = np.array([x, y])
        lam = np.linspace(0.125, 1.0, 8)
        segP = start[None, None, :] * (1 - lam)[None, :, None] + nodes[0][:, None, :] * lam[None, :, None]
        hd0 = np.arctan2(nodes[0][:, 1] - y, nodes[0][:, 0] - x)
        cs, cd = self.body_clear(segP, np.broadcast_to(hd0[:, None], segP.shape[:2]))
        cc = np.minimum(cs, cd)
        cmin0 = np.minimum(cc[:, 4:].min(1), cc[:, :4].min(1) + (c_hard - C_START))
        O0 = OFFk[0]
        do = O0 - o0
        slope_err = np.arctan2(do, DS_ST) - he
        cost = (W_DEV * O0 ** 2 + W_DO * do ** 2 + W_HEAD * slope_err ** 2
                + self.penalty(cs, cd).mean(1))
        cost[cmin0 < c_hard] = INF
        if not np.isnan(prev_at[0]):
            cost += W_HYST * (O0 - prev_at[0]) ** 2
        side_pen = self.side_penalty(ist, OFFk)                              # (K,J)
        cost = cost + side_pen[0]
        costs = [cost]
        lam3 = np.linspace(0.0, 1.0, 5)[1:]
        for k in range(1, N_ST):
            dO = OFFk[k][None, :] - OFFk[k - 1][:, None]           # (from, to)
            A = nodes[k - 1]
            B = nodes[k]
            seg = A[:, None, None, :] * (1 - lam3)[None, None, :, None] + B[None, :, None, :] * lam3[None, None, :, None]
            hd = np.arctan2(B[None, :, 1] - A[:, None, 1], B[None, :, 0] - A[:, None, 0])
            cs, cd = self.body_clear(seg, np.broadcast_to(hd[:, :, None], seg.shape[:3]))
            ok = (np.minimum(cs, cd).min(2) >= c_hard) & (np.abs(dO) <= DO_MAX + 1e-9)
            # 좁은 곳(차체 여유 < 0.25)에서의 횡이동은 크게 벌점 -> 틈 앞에서 미리 정렬 후 직진 진입
            cme = np.minimum(cs, cd).min(2)
            f_t = np.clip((0.25 - cme) / 0.08, 0, 1)
            tot = (costs[-1][:, None] + (W_DO + W_DO_TIGHT * f_t) * dO ** 2 + self.penalty(cs, cd).mean(2)
                   + (W_DEV * OFFk[k] ** 2 + side_pen[k])[None, :])
            if not np.isnan(prev_at[k]):
                tot = tot + (W_HYST * (OFFk[k] - prev_at[k]) ** 2)[None, :]
            tot[~ok] = INF
            back[k] = np.argmin(tot, 0)
            costs.append(tot[back[k], np.arange(J)])
        kk = N_ST - 1
        while kk >= 0 and costs[kk].min() >= INF / 2:
            kk -= 1
        if kk < 0:
            return -1, None, None, ist
        j = int(np.argmin(costs[kk]))
        seq = [j]
        for k in range(kk, 0, -1):
            j = back[k][j]
            seq.append(j)
        seq = seq[::-1]
        return kk, OFFk[np.arange(kk + 1), seq], nodes[np.arange(kk + 1), seq], ist

    def plan_step(self):
        t0 = time.perf_counter()
        if getattr(self, 'paused', False):
            return
        p = self.pose()
        if p is None or self.man is not None:
            return
        x, y, yaw = p
        if getattr(self, 'realign_req', False):
            # localizer 가 여러 위치 후보 중 다른 곳을 1등으로 바꿈(모양이 같은 구간에서 출발 → 달리며 가려냄):
            # 지도 기준 위치가 점프 → 레이스라인 위치·방향(달리는 방향 = 차 방향)을 다시 맞추고 지도 좌표 장애물 기억은 버림
            self.realign_req = False
            self.update_m2o()
            p = self.pose()
            if p is None:
                return
            x, y, yaw = p
            self.clear_recovery()
            self.obs = []
            self.cand_hist = []
            self.mov_tracks = []
            if ALIGN:
                self.align_line(x, y, yaw, force=True)
            else:
                self.idx = None
            print(f'[위치] 후보 바뀜 → 레이스라인 다시 맞춤 ({x:.2f}, {y:.2f})', flush=True)
        if not self.go and ALIGN:
            self.align_line(x, y, yaw)
        i0, o0 = self.project(x, y)
        self.idx = i0
        if self.a.global_only:
            self.plan_global(i0, o0, t0)
            return
        nobs = self.build_dyn(x, y)
        self.tight_static = False
        c_hard = C_HARD
        kk, o_seq, Pn, ist = self.lattice(x, y, yaw, i0, o0, C_HARD)
        tight_mode = False
        if kk < N_ST - 1:
            # 여유 기준으로 막힘 -> 빠듯한 기준(좁은 틈 통과)으로 재탐색, 성공 시 저속
            self.build_raw(x, y)
            self.tight_static = True
            kk2, o2, P2, ist2 = self.lattice(x, y, yaw, i0, o0, C_TIGHT)
            if kk2 > kk:
                kk, o_seq, Pn, ist = kk2, o2, P2, ist2
                tight_mode = True
                c_hard = C_TIGHT
            else:
                self.tight_static = False
        blocked = kk < N_ST - 1
        if DEBUG and blocked and self.now() - getattr(self, 't_dump', 0) > 2.0:
            self.t_dump = self.now()
            pts = [q for _, q in self.obs if len(q)]
            np.savez(f'.sim_tmp/block_{int(self.now())}.npz', pose=np.array([x, y, yaw]),
                     obs=np.vstack(pts) if pts else np.zeros((0, 2)), kk=kk)
        # 막힌 채 거의 정지 -> Hybrid A* 탈출 시도
        if blocked and kk <= 3 and self.go and abs(self.v_meas) < 0.05 and not self.following():
            if self.blocked_t is None:
                self.blocked_t = self.now()
            elif self.now() - self.blocked_t > 0.6:
                self.blocked_t = None
                if self.try_maneuver(x, y, yaw, i0, max(kk, 0)):
                    return
        else:
            self.blocked_t = None
        if kk < 0:
            self.plan = None
            self.stat.update(blocked=True, kk=-1, nobs=nobs, pt=(time.perf_counter() - t0) * 1000)
            return
        pts = np.vstack([np.array([x, y]), Pn])
        P = self.smooth_path(pts)
        cs, cd = self.path_clear(P)
        if np.minimum(cs, cd).min() < c_hard - 0.02:
            P = self.densify(pts)
            cs, cd = self.path_clear(P)
        cP = np.minimum(cs, cd)
        dsp = np.hypot(*np.diff(P, axis=0).T)
        dsm = float(np.mean(dsp)) if len(dsp) else 0.05
        kap = curvature_open(P)
        vlim = np.full(len(P), V_MAX)
        tight = np.minimum(np.clip((cs - c_hard) / (0.28 - c_hard), 0, 1),
                           np.clip((cd - c_hard) / (0.40 - c_hard), 0, 1))
        if not NO_SLOW:
            vlim = np.minimum(vlim, V_MIN_CLR + (V_MAX - V_MIN_CLR) * tight)
        if tight_mode:
            # 빠듯한 구간(여유 < C_HARD)과 그 앞뒤 TIGHT_PAD 만 저속, 나머지는 정상 속도
            narrow = cP < C_HARD
            if narrow.any() and not NO_SLOW:
                pad = max(1, int(TIGHT_PAD / dsm))
                narrow = ndimage.binary_dilation(narrow, iterations=pad)
                vlim[narrow] = np.minimum(vlim[narrow], V_TIGHT)
        elif blocked:
            vlim = np.minimum(vlim, V_BLOCKED)   # 앞이 막힘: 미리 감속해 재계획 여유 확보
        if blocked:
            # 막힘: 마지막 가능 지점보다 STOP_MARGIN 앞에서 정지
            sacc = np.concatenate([[0], np.cumsum(dsp)])
            vlim[sacc > sacc[-1] - STOP_MARGIN] = 0.0
        v = speed_profile(kap, dsm, vlim, abs(self.v_meas), v_end=0.0 if blocked else None)
        if SAFE:
            v = self.guard(P, v)
        self.plan = dict(P=P, v=v, tight=tight, t=self.now())
        self.prev_o = (ist[:kk + 1], o_seq)
        self.update_sides(i0, ist[:kk + 1], o_seq)
        self.pub_path.publish(self.to_path(P))
        self.stat.update(blocked=blocked, kk=kk, nobs=nobs, o0=o0, cmin=float(cP.min()), tight=tight_mode,
                         pt=(time.perf_counter() - t0) * 1000)

    def plan_global(self, i0, o0, t0):
        # --global-only: local planner 없이 레이스라인(global path) 앞 구간을 그대로 추종
        idx = (i0 + np.arange(int(N_ST * DS_ST / self.ds) + 1)) % self.n
        P = self.R[idx]
        v = speed_profile(self.kap[idx], self.ds, np.full(len(P), V_MAX), abs(self.v_meas))
        self.plan = dict(P=P, v=v, tight=np.ones(len(P)), t=self.now())
        self.stat.update(blocked=False, kk=N_ST - 1, nobs=0, o0=o0, cmin=0.0, tight=False,
                         pt=(time.perf_counter() - t0) * 1000)

    # ---------- 회피 방향 유지 ----------
    def obs_clusters(self, i0):
        """장애물 점 -> 레이스라인 기준 (진행 s 범위, 횡 d 범위) 덩어리. 차 앞 -0.5~7.5m만"""
        P = self.obs_P
        if len(P) == 0:
            return []
        if not hasattr(self, 'rkdt'):
            self.rkdt = cKDTree(self.R)
        _, ii = self.rkdt.query(P)
        d = ((P - self.R[ii]) * self.N[ii]).sum(1)
        rel = ((ii - i0) % self.n) * self.ds
        rel = np.where(rel > self.L - 0.5, rel - self.L, rel)
        k = (rel > -0.5) & (rel < 7.5) & (np.abs(d) < 2.0)
        if not k.any():
            return []
        rel, d = rel[k], d[k]
        o = np.argsort(rel)
        rel, d = rel[o], d[o]
        cut = np.where(np.diff(rel) > 0.5)[0] + 1
        out = []
        for a, b in zip(np.r_[0, cut], np.r_[cut, len(rel)]):
            if b - a < 3:
                continue
            s_car = i0 * self.ds
            out.append(dict(s0=(s_car + rel[a]) % self.L, s1=(s_car + rel[b - 1]) % self.L, rel0=rel[a],
                            dlo=float(d[a:b].min()), dhi=float(d[a:b].max())))
        return out

    def cdist(self, a, b):
        """원형 진행거리 b - a (-L/2 ~ L/2)"""
        return (b - a + self.L / 2) % self.L - self.L / 2

    def update_sides(self, i0, ist, o_seq):
        s_car = i0 * self.ds
        self.sides = [c for c in self.sides if self.cdist(s_car, c['s1'] + 0.5) > 0]   # 지나간 장애물 해제
        s_st = ist * self.ds
        for cl in self.obs_clusters(i0):
            if cl['rel0'] > SIDE_COMMIT:
                continue
            inr = np.array([self.cdist(cl['s0'] - 0.2, s) >= 0 and self.cdist(s, cl['s1'] + 0.2) >= 0 for s in s_st])
            if not inr.any():
                continue
            om = float(np.mean(o_seq[inr]))
            sm = 0.5 * (cl['s0'] + cl['s1'] + (self.L if cl['s1'] < cl['s0'] else 0))
            for c in self.sides:
                cm = 0.5 * (c['s0'] + c['s1'] + (self.L if c['s1'] < c['s0'] else 0))
                if abs(self.cdist(cm, sm)) < 1.0:
                    # 장애물 가장자리는 보이는 만큼 넓혀 감(한 번 본 면은 유지)
                    c.update(s0=cl['s0'], s1=cl['s1'], dlo=min(c['dlo'], cl['dlo']), dhi=max(c['dhi'], cl['dhi']))
                    # 경로가 장애물 반대편 가장자리 너머로 확실히 넘어갔을 때만 변경(= 정한 쪽이 막힘)
                    flip = om < c['dlo'] if c['side'] > 0 else om > c['dhi']
                    if flip:
                        c['side'] = -c['side']
                        self.get_logger().info(f'회피 방향 변경 s={sm % self.L:.1f} -> {"왼" if c["side"] > 0 else "오른"} '
                                               f'(경로 {om:+.2f}, 장애물 {c["dlo"]:+.2f}~{c["dhi"]:+.2f}, 앞 {cl["rel0"]:.1f}m)')
                    break
            else:
                # 이미 옆/뒤에 있는 덩어리(방금 해제한 장애물의 남은 점 등)는 새로 정하지 않음 -> 통과 직후 반대편 벌점 방지
                if cl['rel0'] < 0.5:
                    continue
                # 경로가 덩어리 한쪽 끝 바깥을 확실히 지날 때만 결정(일부만 보인 덩어리 중앙 기준으로 정하면 엉뚱한 쪽 확정)
                if om > cl['dhi']:
                    side = 1
                elif om < cl['dlo']:
                    side = -1
                else:
                    continue
                self.sides.append(dict(s0=cl['s0'], s1=cl['s1'], dlo=cl['dlo'], dhi=cl['dhi'], side=side))
                self.get_logger().info(f'회피 방향 결정 s={sm % self.L:.1f} -> {"왼" if side > 0 else "오른"} '
                                       f'(경로 {om:+.2f}, 장애물 {cl["dlo"]:+.2f}~{cl["dhi"]:+.2f}, 앞 {cl["rel0"]:.1f}m)')

    def side_penalty(self, ist, OFFk):
        pen = np.zeros(OFFk.shape)
        if not self.sides:
            return pen
        s_st = ist * self.ds
        for c in self.sides:
            for k, s in enumerate(s_st):
                if self.cdist(c['s0'] - 1.2, s) >= 0 and self.cdist(s, c['s1'] + 0.4) >= 0:
                    # 왼쪽 통과로 정했으면 장애물 오른쪽 끝(dlo)보다 오른쪽 노드에 벌점, 반대도 같음
                    wrong = OFFk[k] < c['dlo'] if c['side'] > 0 else OFFk[k] > c['dhi']
                    pen[k] += W_SIDE * wrong
        return pen

    def path_clear(self, P):
        if len(P) < 2:
            return self.clear2(P)
        d = np.gradient(P, axis=0)
        return self.body_clear(P, np.arctan2(d[:, 1], d[:, 0]))

    def station_offsets(self, Rk, Nk, c_hard):
        """정거장별 횡오프셋 후보 = 균일격자 + clearance 능선(틈 중앙) 최대 N_RIDGE개"""
        K = len(Rk)
        fine = np.arange(OFFS[0], OFFS[-1] + 1e-9, 0.01)
        Q = Rk[:, None, :] + Nk[:, None, :] * fine[None, :, None]
        c = self.clear(Q.reshape(-1, 2)).reshape(K, len(fine))
        peak = (c[:, 1:-1] >= c[:, :-2]) & (c[:, 1:-1] > c[:, 2:]) & (c[:, 1:-1] >= c_hard) & (c[:, 1:-1] < 0.6)
        out = np.full((K, len(OFFS) + N_RIDGE), 99.0)
        out[:, :len(OFFS)] = OFFS
        for k in range(K):
            idx = np.where(peak[k])[0] + 1
            if len(idx):
                idx = idx[np.argsort(np.abs(fine[idx]))][:N_RIDGE]
                out[k, len(OFFS):len(OFFS) + len(idx)] = fine[idx]
        return out

    def smooth_path(self, pts):
        d = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
        keep = np.concatenate([[True], np.diff(d) > 1e-4])
        pts, d = pts[keep], d[keep]
        if len(pts) < 3:
            return self.densify(pts)
        cs = CubicSpline(d, pts, bc_type='natural')
        return cs(np.arange(0, d[-1], 0.05))

    @staticmethod
    def densify(pts):
        out = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            L = math.hypot(*(b - a))
            n = max(1, int(L / 0.05))
            for t in np.linspace(0, 1, n + 1)[1:]:
                out.append(a + (b - a) * t)
        return np.array(out)

    # ---------- 제어 ----------
    def control_step(self):
        tnow = self.now()
        self.update_m2o()
        p = self.pose()
        cmd = Twist()
        if PROF is not None and self.go and tnow - getattr(self, 'm2o_stamp', tnow) > LOC_TIMEOUT:
            if not getattr(self, 'loc_warned', False):          # 위치추정 끊김 → 정지(재개되면 다시 달림)
                self.get_logger().warn(f'위치추정(map→odom) {tnow - self.m2o_stamp:.1f} s 끊김 → 정지')
                self.loc_warned = True
            self.pub.publish(cmd)
            return
        self.loc_warned = False
        if p is None or not self.go or getattr(self, 'paused', False):
            self.pub.publish(cmd)
            return
        if self.t_go is None:
            with self.line_lock:        # 계획 스레드의 출발 정렬이 끝날 때까지
                pass
            self.t_go = tnow
            self.lap_t0 = tnow
            self.get_logger().info('출발!')
        x, y, yaw = p
        self.lap_check(tnow)
        if PROF is not None:
            self.check_lost(tnow, x, y, yaw)
        if tnow < self.recover_until:
            # 후진하며 차 앞머리를 가려던 방향으로 돌림 (yaw rate 부호 = 목표 회전 방향)
            cmd.linear.x = -0.3
            cmd.angular.z = 0.3 * 0.8 * K_MAX * self.recover_steer
            self.pub.publish(cmd)
            return
        if self.man is not None:
            self.follow_maneuver(tnow, x, y, yaw)
            return
        pl = self.plan
        if pl is None or len(pl['P']) < 3:
            self.pub.publish(cmd)
            return
        P, v = pl['P'], pl['v']
        rx, ry = x - REAR * math.cos(yaw), y - REAR * math.sin(yaw)
        d = np.hypot(P[:, 0] - rx, P[:, 1] - ry)
        ic = int(np.argmin(d))
        vref = float(v[min(ic + 2, len(v) - 1)])
        ld = float(np.clip(0.25 + 0.55 * max(abs(self.v_meas), vref * 0.8), 0.35, 0.85))
        # 좁은 곳에서는 lookahead 축소(코너 깎기 감소)
        tmin = float(pl['tight'][ic:ic + 25].min()) if ic < len(P) - 1 else 1.0
        ld = max(0.22 if self.stat.get('tight') else 0.28, ld * (0.6 + 0.4 * tmin))
        # 후륜축에서 ld 만큼 떨어진 경로점
        far = np.where((d >= ld) & (np.arange(len(P)) > ic))[0]
        it = int(far[0]) if len(far) else len(P) - 1
        tx, ty = P[it]
        dx, dy = tx - rx, ty - ry
        al = math.atan2(dy, dx) - yaw
        Ld = max(math.hypot(dx, dy), 0.2)
        kap = 2 * math.sin(al) / Ld
        kap = max(-K_MAX, min(K_MAX, kap))
        vcmd = min(vref, math.sqrt(A_LAT / max(abs(kap), 1e-3)))
        if abs(math.atan2(math.sin(al), math.cos(al))) > 1.4:
            vcmd = min(vcmd, 0.3)
        cmd.linear.x = vcmd
        cmd.angular.z = vcmd * kap
        self.pub.publish(cmd)
        self.check_stuck(tnow, vcmd, kap)
        if tnow - self.t_log > 0.5:
            self.t_log = tnow
            st = self.stat
            print(f'[{tnow - self.t_go:6.1f}s] lap{self.laps + 1} s={self.s[self.idx] if self.idx is not None else 0:5.1f} '
                  f'v={self.v_meas:4.2f}/{vcmd:4.2f} o={st.get("o0", 0):+.2f} clr={st.get("cmin", 0):.2f} '
                  f'obs={st.get("nobs", 0)} {"BLOCK" if st.get("blocked") else ""}{" TIGHT" if st.get("tight") else ""} k={st.get("kk")} '
                  f'plan={st.get("pt", 0):.0f}ms', flush=True)

    def check_lost(self, tnow, x, y, yaw):
        """위치 잃음 경고(주행은 그대로): 추정 진행 방향이 레이스라인과 반대(> 90°) 1.5 s 이상 또는 레이스라인에서 1.2 m 넘게 2 s 이상.
        좁은 통로에서는 방향이 뒤집힌 자세도 벽이 잘 맞아 localizer 점수로는 못 잡는다(시뮬 확인) → 레이스라인 기준으로 본다."""
        if self.idx is None or self.man is not None or tnow < self.recover_until:
            self.lost_t = None
            return
        i = int(self.idx) % self.n
        he = math.atan2(math.sin(yaw - math.atan2(self.T[i, 1], self.T[i, 0])),
                        math.cos(yaw - math.atan2(self.T[i, 1], self.T[i, 0])))
        off = abs((x - self.R[i, 0]) * self.N[i, 0] + (y - self.R[i, 1]) * self.N[i, 1])
        why = '진행 방향이 레이스라인과 반대' if abs(he) > math.pi / 2 else (f'레이스라인에서 {off:.1f} m' if off > 1.2 else None)
        if why is None:
            if getattr(self, 'lost_t', None) is not None and getattr(self, 'lost_warn', 0.0) > self.lost_t:
                self.get_logger().info('위치 회복(레이스라인 방향·거리 정상)')
            self.lost_t = None
            return
        if getattr(self, 'lost_t', None) is None:
            self.lost_t = tnow
        lim = 1.5 if abs(he) > math.pi / 2 else 2.0
        if tnow - self.lost_t > lim and tnow - getattr(self, 'lost_warn', 0.0) > 3.0:
            self.lost_warn = tnow
            self.get_logger().warn(f'위치 불확실({why}) → 이상하면 정지 후 차를 출발 위치에 놓고 r Enter(재위치)')

    def check_stuck(self, tnow, vcmd, kap=0.0):
        if vcmd > 0.15 and abs(self.v_meas) < 0.04:
            if self.stuck_t is None:
                self.stuck_t = tnow
            elif tnow - self.stuck_t > 1.2:
                self.stuck_t = None
                self.mark_contact(1.0)
                p = self.pose()
                if (p is not None and self.idx is not None and not self.a.global_only
                        and self.try_maneuver(*p, self.idx, 0)):
                    return
                pref = math.copysign(1.0, kap) if abs(kap) > 0.1 else 0.0
                self.start_reverse(tnow, pref)
        else:
            self.stuck_t = None

    # ---------- Hybrid A* 탈출 ----------
    def try_maneuver(self, x, y, yaw, i0, kk):
        if SAFE:
            # 안전 모드: 막혀도 스스로 꺾어 빠져나오지 않는다(좁은 곳 기동 중 접촉 위험) → 정지 대기.
            # 5 s 넘게 갇히면 규정상 조종기 정지 후 심판이 방향 전환 → 재출발
            if self.now() - getattr(self, '_t_wait_log', -99.0) > 3.0:
                self._t_wait_log = self.now()
                print('[대기] 앞이 막힘 → 안전 모드: 탈출 기동 안 함, 정지해서 기다림', flush=True)
            return False
        self.pub.publish(Twist())
        t0 = time.time()
        step = int(round(DS_ST / self.ds))
        d0 = max(1.6, (kk + 2) * DS_ST + 0.6)
        goal = None
        for dist in np.arange(d0, 6.0, 0.25):
            j = (i0 + int(dist / self.ds)) % self.n
            th = math.atan2(self.T[j, 1], self.T[j, 0])
            if np.minimum(*self.body_clear(self.R[j][None], np.array([th]))).min() >= 0.25:
                goal = (self.R[j, 0], self.R[j, 1], th)
                break
        if goal is None:
            self.get_logger().warn('탈출 목표점 없음')
            return False
        # 로컬 clearance 격자 미리 계산 -> 탐색 중 충돌검사는 배열 인덱싱만
        res = 0.025
        half = 0.5 * math.hypot(goal[0] - x, goal[1] - y) + 1.5
        cx, cy = (x + goal[0]) / 2, (y + goal[1]) / 2
        n = int(2 * half / res)
        gx = cx - half + (np.arange(n) + 0.5) * res
        gy = cy - half + (np.arange(n) + 0.5) * res
        XX, YY = np.meshgrid(gx, gy)
        G = self.clear(np.stack([XX.ravel(), YY.ravel()], 1)).reshape(n, n)
        ox, oy = cx - half, cy - half

        def lookup(Q):
            ix = ((Q[:, 0] - ox) / res).astype(int)
            iy = ((Q[:, 1] - oy) / res).astype(int)
            inside = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
            out = np.zeros(len(Q))
            out[inside] = G[iy[inside], ix[inside]]
            return out

        def body_c(P, H):
            c = np.full(len(P), 9.0)
            u = np.stack([np.cos(H), np.sin(H)], 1)
            for off in BODY_OFF:
                c = np.minimum(c, lookup(P + off * u))
            return c

        thr = C_TIGHT + 0.005
        c_start = float(body_c(np.array([[x, y]]), np.array([yaw]))[0])

        def ok_body(P, H):
            # 시작점 0.35m 이내는 현재 clearance 까지 허용(이미 붙어 있어도 빠져나오는 동작 탐색)
            near = np.hypot(P[:, 0] - x, P[:, 1] - y) < 0.35
            t = np.where(near, min(thr, c_start - 0.01), thr)
            return body_c(P, H) >= t

        path = hybrid_astar.plan((x, y, yaw), goal, ok_body, lambda P: lookup(P) >= 0.13, max_time=MAN_TIME)
        dt = time.time() - t0
        if path is None or len(path) < 2:
            self.get_logger().warn(f'Hybrid A* 실패 ({dt:.2f}s)')
            return False
        A = np.array(path)
        A[0, 3] = A[1, 3]
        nrev = int((A[:, 3] < 0).sum())
        self.get_logger().warn(f'Hybrid A* 탈출 경로: {len(A)}점, 후진 {nrev}점 ({dt:.2f}s)')
        segs = []
        cur = [A[0]]
        for a in A[1:]:
            if a[3] != cur[-1][3] and len(cur) > 1:
                segs.append(np.array(cur))
                cur = [cur[-1].copy()]
                cur[0][3] = a[3]
            cur.append(a)
        segs.append(np.array(cur))
        self.man = dict(segs=segs, k=0, t0=self.now())
        self.pub_path.publish(self.to_path(A[:, :2]))
        return True

    def follow_maneuver(self, tnow, x, y, yaw):
        cmd = Twist()
        mn = self.man
        if abs(self.v_meas) > 0.05:
            mn['t_move'] = tnow
        if tnow - mn['t0'] > 20.0 or tnow - mn.get('t_move', mn['t0']) > 1.5:
            self.get_logger().warn('탈출 기동 정지/시간초과 -> 해제')
            S = mn['segs'][mn['k']]
            self.mark_contact(S[-1, 3] if S[-1, 3] != 0 else 1.0)
            self.man = None
            self.pub.publish(cmd)
            # 장애물에 닿아 있으면 라이다 최소거리(0.12m) 안이라 안 보이고 기억도 사라져 같은 전진 경로를 반복 -> 일단 후진
            self.start_reverse(tnow, 0.0)
            return
        S = mn['segs'][mn['k']]
        d = S[-1, 3] if S[-1, 3] != 0 else 1.0
        # 후륜축 기준 경로
        Rr = S[:, :2] - REAR * np.stack([np.cos(S[:, 2]), np.sin(S[:, 2])], 1)
        rx, ry = x - REAR * math.cos(yaw), y - REAR * math.sin(yaw)
        dist = np.hypot(Rr[:, 0] - rx, Rr[:, 1] - ry)
        ic = int(np.argmin(dist))
        end = Rr[-1]
        hd = np.array([math.cos(yaw), math.sin(yaw)]) * d
        if math.hypot(*(end - [rx, ry])) < 0.08 or (ic == len(Rr) - 1 and np.dot(end - [rx, ry], hd) < 0.02):
            mn['k'] += 1
            if mn['k'] >= len(mn['segs']):
                self.get_logger().info('탈출 기동 완료')
                self.man = None
                self.prev_o = None
                self.obs_keep_t = tnow
            self.pub.publish(cmd)
            return
        ld = 0.3
        far = np.where((dist >= ld) & (np.arange(len(Rr)) > ic))[0]
        tx, ty = Rr[far[0]] if len(far) else end
        hdg = yaw if d > 0 else yaw + math.pi
        al = math.atan2(ty - ry, tx - rx) - hdg
        Ld = max(math.hypot(tx - rx, ty - ry), 0.1)
        kap = max(-K_MAX, min(K_MAX, 2 * math.sin(al) / Ld))
        u = 0.25
        cmd.linear.x = u * d
        cmd.angular.z = u * kap
        self.pub.publish(cmd)
        if tnow - self.t_log > 0.5:
            self.t_log = tnow
            print(f'  [기동] seg {mn["k"] + 1}/{len(mn["segs"])} dir={d:+.0f} ic={ic}/{len(Rr)} '
                  f'end_d={math.hypot(*(end - [rx, ry])):.2f} pos=({x:.2f},{y:.2f},{yaw:+.2f}) kap={kap:+.2f} '
                  f'v={self.v_meas:+.2f}', flush=True)

    def mark_contact(self, d):
        """막혀서 못 움직인 쪽(d=+1 앞코, -1 꽁무니) 바로 앞에 가상 장애물 점 8s"""
        p = self.pose()
        if p is None:
            return
        x, y, yaw = p
        u = np.array([math.cos(yaw), math.sin(yaw)])
        nrm = np.array([-u[1], u[0]])
        c = np.array([x, y]) + d * (BODY_FRONT if d > 0 else BODY_REAR) * u
        P = c + np.linspace(-0.15, 0.15, 11)[:, None] * nrm
        self.virt.append((self.now() + 8.0, P))
        self.get_logger().warn(f'{"앞" if d > 0 else "뒤"} 막힘 -> 가상 장애물 표시')

    def start_reverse(self, tnow, pref):
        if SAFE:
            self.get_logger().warn('정지 감지 -> 안전 모드: 후진 안 함(대기)')
            self.stuck_t = None
            return False
        # 연달아 막히면(6s 안) 후진을 점점 길게: 0.9 -> 1.6 -> 2.3s
        self.n_rev = getattr(self, 'n_rev', 0) + 1 if tnow - getattr(self, 't_rev', -99.0) < 6.0 else 1
        self.t_rev = tnow
        rt = REV_T + 0.7 * min(self.n_rev - 1, 2)
        st = self.pick_reverse(pref)
        if st is None:
            if SAFE:
                # 안전 모드: 뒤가 막혀 있을 수 있음(상대 차 등) → 후진하지 않고 대기
                self.get_logger().warn('정지 감지 -> 후진 경로 검사 실패 → 후진 안 함(대기)')
                self.stuck_t = None
                return False
            # 손 떼고 달려야 하므로 대기하지 않음: 검사 실패해도 가려던 쪽으로 조향하며 후진(앞코 돌리기)
            st = pref
            self.get_logger().warn(f'정지 감지 -> 후진 검사 실패, 그래도 후진(조향 {st:+.0f}, {rt:.1f}s)')
        else:
            self.get_logger().warn(f'정지 감지 -> 후진(조향 {st:+.0f}, {rt:.1f}s)')
        self.recover_until = tnow + rt
        self.recover_steer = st
        self.stuck_t = None
        return True

    def pick_reverse(self, pref):
        """후진 궤적(0.3m/s x REV_T) 충돌검사: 선호 조향 -> 직진 -> 반대 순"""
        p = self.pose()
        if p is None:
            return None
        x0, y0, th0 = p
        cs0, cd0 = self.body_clear(np.array([[x0, y0]]), np.array([th0]))
        thr = min(C_HARD - 0.03, float(min(cs0.min(), cd0.min())) - 0.005)
        for st in dict.fromkeys([pref, 0.0, -pref, 1.0, -1.0]):
            w = 0.3 * 0.8 * K_MAX * st
            x, y, th = x0, y0, th0
            P, H = [], []
            for _ in range(int(REV_T / 0.05)):
                th += w * 0.05
                x -= 0.3 * 0.05 * math.cos(th)
                y -= 0.3 * 0.05 * math.sin(th)
                P.append((x, y))
                H.append(th)
            cs, cd = self.body_clear(np.array(P), np.array(H))
            if np.minimum(cs, cd).min() >= thr:
                return st
        return None

    def lap_check(self, tnow):
        if self.idx is None:
            return
        if self.last_idx_for_lap is not None:
            # 출발 직후(출발점이 레이스라인 시작점 살짝 뒤) 통과는 랩으로 세지 않음: 랩1 시간은 엔터 시점부터
            if self.last_idx_for_lap > self.n * 0.9 and self.idx < self.n * 0.1 and tnow - self.lap_t0 > 5.0:
                self.laps += 1
                lt = tnow - self.lap_t0
                self.lap_t0 = tnow
                print(f'=== LAP {self.laps}: {lt:.2f}s ===', flush=True)
        self.last_idx_for_lap = self.idx


def curvature_open(P):
    if len(P) < 3:
        return np.zeros(len(P))
    k = np.zeros(len(P))
    a, b, c = P[:-2], P[1:-1], P[2:]
    d1 = (c - a) / 2
    d2 = c - 2 * b + a
    num = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    k[1:-1] = num / np.maximum(np.hypot(d1[:, 0], d1[:, 1]) ** 3, 1e-9)
    k[0], k[-1] = k[1], k[-2]
    return ndimage.uniform_filter1d(k, 5)


class CmdAdapter:
    """Twist(속도, 회전속도 ω = v·κ)를 받아 로봇 명령(CmdSender: 속도 + 조향각 δ = atan(L·κ))으로 발행."""

    def __init__(self, sender):
        self.s = sender
        self.steer = 0.0

    def publish(self, tw):
        v, w = tw.linear.x, tw.angular.z
        if abs(v) > 1e-3:
            self.steer = math.atan(WB * w / v)
        elif abs(w) < 1e-6:
            self.steer = 0.0
        self.s.send(v, self.steer)


def stop_car(node, n=10):
    """정지 명령(속도 0) 반복 발행: Gazebo 플러그인은 마지막 명령을 유지하므로 종료 전에 반드시 필요"""
    node.go = False
    for _ in range(n):
        try:
            node.pub.publish(Twist())
        except Exception:
            return
        time.sleep(0.03)


def main():
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    base = os.path.join(ws, 'maps', 'exam', 'map')
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=base + '.yaml')
    ap.add_argument('--line', default=None, help='기본: MAP_raceline.csv')
    ap.add_argument('--init', nargs=3, type=float)
    ap.add_argument('--traj', default=None, help='매핑 주행 궤적(지도 미관측 보정). 기본: MAP_traj.csv')
    ap.add_argument('--go', action='store_true', help='대기 없이 바로 출발(테스트용)')
    ap.add_argument('--enter', action='store_true', help='엔터로 출발(exam.py 통합 실행용)')
    ap.add_argument('--odom', action='store_true', help='(호환용) --init 없으면 항상 odom 모드')
    ap.add_argument('--slow', action='store_true', help='좁은 곳 감속 켬(예전 기본 동작)')
    ap.add_argument('--robot', default=None, help='실차 모드: limo1 | limo_pro (프로파일). 위치는 localizer.py의 TF map→odom')
    ap.add_argument('--calib', default=None, help='로봇별 보정 yaml')
    ap.add_argument('--steer', type=float, default=0.0, help='실차: 조향 배율 직접 지정(보정 파일 steer_scale 대신, 작을수록 더 꺾음)')
    ap.add_argument('--sim', action='store_true', help='--robot 과 함께: 시뮬 시간 사용(실차 흉내 시뮬)')
    ap.add_argument('--vmax', type=float, default=None, help='최고 속도 m/s (첫 실차 시험은 0.3~0.5)')
    ap.add_argument('--clear', type=float, default=None, help='벽 여유(레이스라인 raceline.py --clear 와 같은 값, 기본 0.30)')
    ap.add_argument('--alat', type=float, default=None, help='커브 감속 횡가속 한계(기본 2.2, 1.2 = 급커브 감속)')
    ap.add_argument('--lite', action='store_true', help='계산 줄이기(Jetson Nano): 정거장 12개, 횡후보 0.12 m, 능선 3')
    ap.add_argument('--no-lite', action='store_true', help='실차 프로파일이 lite 를 기본으로 켜도(planner.lite) 끈다')
    ap.add_argument('--no-learn', action='store_true', help='실차: 주행 중 조향 자동 보정 끄기(보정 파일 값 고정)')
    ap.add_argument('--no-align', action='store_true', help='출발 전 레이스라인을 차 위치·방향에 맞추지 않음')
    ap.add_argument('--global-only', action='store_true',
                    help='local planner 끔: 레이스라인만 추종(장애물 회피 없음, Q1 장애물 없는 맵 전용)')
    a = ap.parse_args()
    global NO_SLOW
    NO_SLOW = not (a.slow or SAFE)
    stem = os.path.splitext(a.map)[0]
    if a.line is None:
        a.line = stem + '_raceline.csv'
    if a.traj is None and os.path.exists(stem + '_traj.csv'):
        a.traj = stem + '_traj.csv'
    a.odom = a.init is None
    a.sim_time = True
    global PROF, WB, REAR, K_MAX, TRACK_RATIO, V_MAX, M2O_TAU, LEARN, ALIGN, C_SOFT
    if a.clear:
        C_SOFT = a.clear
    elif a.robot:
        C_SOFT = 0.22                                   # 실차 기본(레이스라인 clear 0.22 와 같게)
    global A_LAT
    if a.alat:
        A_LAT = a.alat
    LEARN = not a.no_learn
    ALIGN = not a.no_align
    if a.vmax is not None:
        V_MAX = a.vmax
    if a.robot:
        from robot_profile import load_profile
        PROF = load_profile(a.robot, a.calib)
        if a.steer > 0:
            PROF.setdefault('calib', {})['steer_scale'] = a.steer
            print(f'[조향 배율] {a.steer:.3f} (직접 지정)', flush=True)
    if (a.lite or lite_wanted('auto', PROF)) and not a.no_lite:
        set_lite()
        print(f'[lite] 정거장 {N_ST}개({N_ST * DS_ST:.1f} m), 횡후보 {len(OFFS)}개, 능선 {N_RIDGE}', flush=True)
    if a.robot:
        print(f'[차체] {set_body(PROF)}', flush=True)
        veh = PROF['vehicle']
        WB = float(veh['wheelbase'])
        REAR = WB / 2                                   # LIMO base_link = 앞뒤 바퀴 가운데
        K_MAX = math.tan(0.9 * float(veh.get('max_steer_center', 0.41))) / WB
        TRACK_RATIO = float(veh.get('track', 0.172)) / (2 * WB)
        a.odom = False                                  # map→odom 은 localizer.py 가 발행
        a.init = None                                   # localizer 가 _traj.csv 출발 pose 로 초기화(/initialpose 안 보냄)
        a.sim_time = a.sim
        M2O_TAU = 0.5                                   # 자체 PF는 AMCL보다 매끄러움 → 보정을 빨리 따라감
        print(f'[실차 모드] {PROF["name"]}: 명령 {PROF["topics"]["cmd"]}, WB {WB}, K_MAX {K_MAX:.2f}, V_MAX {V_MAX}, '
              f'sim_time {a.sim_time}', flush=True)
    elif os.environ.get('SIM_BODY'):            # 시뮬 테스트 전용: 가제보 차 크기 "길이,폭" (실차는 프로파일)
        Lb, Wb = (float(v) for v in os.environ['SIM_BODY'].split(','))
        print(f'[차체] 시뮬 SIM_BODY {set_body({"vehicle": {"length": Lb, "width": Wb}})}', flush=True)
    # Ctrl+C 를 rclpy 가 가로채 통신을 먼저 끊지 않게: KeyboardInterrupt 로 받아 정지 명령을 보낸 뒤 종료
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Race(a)
    try:
        run(node, a)
    except KeyboardInterrupt:
        pass
    finally:
        stop_car(node)
        print('\n정지 명령 발행 후 종료', flush=True)
        if rclpy.ok():
            rclpy.shutdown()


def run(node, a):
    if a.init:
        # AMCL 이 구독 시작 + map->odom TF 가 나올 때까지 반복 발행
        t0 = time.time()
        sent = 0
        while rclpy.ok() and time.time() - t0 < 60:
            if node.count_subscribers('/initialpose') > 0:
                node.send_initialpose(*a.init)
                sent += 1
            t1 = time.time()
            while time.time() - t1 < 0.5:
                rclpy.spin_once(node, timeout_sec=0.05)
            if sent >= 2 and node.tfb.can_transform('map', 'odom', Time()):
                break
        print(f'초기 pose 설정 완료 ({sent}회 발행)', flush=True)
    # TF/스캔/첫 계획 준비
    t0 = time.time()
    while rclpy.ok() and (node.plan is None) and time.time() - t0 < 30:
        node.update_m2o()
        rclpy.spin_once(node, timeout_sec=0.05)
    if a.go:
        print('READY', flush=True)
    elif a.enter:                      # 통합 실행(exam.py): 엔터로 출발
        print('READY - 엔터를 누르면 즉시 출발', flush=True)

        def wait_enter():
            try:
                input()
            except EOFError:
                return
            node.go = True
        threading.Thread(target=wait_enter, daemon=True).start()
    else:                              # 단계별 실행: 다른 터미널에서 출발 명령 실행
        print('READY - 다른 터미널에서 출발 명령:  python3 scripts/race/go.py', flush=True)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.go = False
        ex.shutdown(timeout_sec=0.5)


if __name__ == '__main__':
    main()

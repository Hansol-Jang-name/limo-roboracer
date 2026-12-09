"""local_planner / controller 공용: race_driver.Race 의 메서드(알고리즘)를 그대로 쓰되, 노드 구성만 새로 한다."""
import math
import os
import shutil
from types import SimpleNamespace

from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node

from limo_race import common

import race_driver as rd  # noqa: E402


class RaceBase(rd.Race):
    """rd.Race 를 상속하지만 __init__ 은 Node 만 초기화(타이머·구독은 각 노드가 만든다)."""

    def init_node(self, name, prm):
        Node.__init__(self, name, parameter_overrides=[
            __import__('rclpy').parameter.Parameter('use_sim_time', value=prm['sim'])])
        common.declare(self, prm)
        self.a = SimpleNamespace(odom=False, global_only=prm.get('global_only', False), go=prm.get('go', False))
        self.v_meas = 0.0
        self.m2o = None
        self.t_m2o = 0.0
        self.go = self.a.go
        self.idx = None
        self.stat = {}
        self.t_log = 0.0
        self.line_lock = __import__('threading').Lock()

    # set_line / align_line 은 race_driver.Race 것을 그대로 쓴다(출발 전 정렬: local_planner 가 하고 controller 로 전달)


def wait_map_line(tag, need_map=True):
    """/map, /map_traj, /race/raceline 을 받아 (지도 yaml 임시 경로, 궤적 csv 또는 None, 레이스라인 N×2, tmp)."""
    specs = {'line': ('/race/raceline', Path)}
    if need_map:
        specs.update(map=('/map', OccupancyGrid), traj=('/map_traj', Path))
    print(f'[{tag}] {", ".join(v[0] for v in specs.values())} 대기...', flush=True)
    got = common.wait_topics(specs, what=f'[{tag}] ')
    if got is None:
        return None
    R = common.path_array(got['line'])
    if not need_map:
        return None, None, R, None
    tmp = common.tmp_dir(tag)
    T = common.path_array(got['traj'], with_yaw=True)
    yml = common.write_map(got['map'], os.path.join(tmp, 'map'), T if len(T) else None)
    traj = os.path.join(tmp, 'map_traj.csv') if len(T) else None
    return yml, traj, R, tmp


def cleanup(tmp):
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)


def stop_tf(node):
    """TF 전용 스레드 종료(안 하면 rclpy 종료 후에도 대기 상태로 남아 프로세스가 안 끝남 → launch 가 SIGTERM)."""
    tfl = getattr(node, 'tfl', None)
    if tfl is not None and hasattr(tfl, 'executor'):
        try:
            tfl.executor.shutdown(timeout_sec=1.0)
            tfl.dedicated_listener_thread.join(timeout=1.0)
        except Exception:
            pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

"""bringup: 통합본 — 명령 하나로 매핑 → 지도 저장 → global path 생성 → 주행 준비 → 출발.

  ros2 run limo_race bringup robot:=limo_pro map:=NAME [vmax:=0.5]
  (로봇 호스트에서 명령 한 줄로: bash ~/Documents/limo-roboracer/scripts/real/run.sh — 드라이버·컨테이너까지 띄움)

키 (터미널에서 치거나 run.sh 가 전달):
  Enter   다음 단계: 1) 매핑 끝 → 지도 저장  /  READY 뒤 → 출발
  y Enter 저장 경고(루프 보정 없음)일 때 그 지도로 진행
  r Enter 재위치: 차를 출발 위치(매핑 끝 자세)에 놓고 누르면 위치추정을 그 자세로 다시 잡는다
          (제공 지도처럼 매핑 궤적이 없으면: 지금 위치 반경 1 m 에서 자동으로 다시 찾음)
  Ctrl+C  (또는 q Enter) 언제든 정지 명령 후 전체 종료
단계:
  1) 매핑(mapping.launch): 한 바퀴 돌고 출발점 근처(진행 방향 같게)에 세운 뒤 Enter → 지도 저장(루프 보정) → 매핑 종료
  2) global path(map_server + raceline_generator) 생성·저장 (자동)
  3) 주행(race.launch) READY → Enter (또는 다른 터미널에서 ros2 run limo_race go) → 출발
로그: 화면 출력 전체를 maps/real/logs/NAME_날짜_시각.log 에도 저장(log:=경로 로 지정 가능).
인자(launch 와 같다): calib:=auto  sim:=false  own_odom:=false  viz:=true  lite:=auto  slow:=true  global_only:=false
      skip_mapping:=true (이미 저장한 NAME 지도로 2)부터)   skip_raceline:=true (NAME_raceline.csv 있으면 3)부터)
      ctl:=파일 (키를 이 FIFO 에서도 받는다 — run.sh 용)
      prep:=true (레이스라인까지만 만들고 끝 — 경기 전 미리 생성, run.sh prep)
READY 전에 Enter = 출발 예약: 위치가 확정돼 READY 가 뜨는 즉시 출발(다시 누를 필요 없음).
"""
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time

from limo_race import common
from limo_race.tools import ros_params

DEF = dict(robot='limo_pro', calib='auto', map='map', vmax='1.0', sim='false', own_odom='false', viz='true',
           lite='auto', slow='true', global_only='false', skip_mapping='false', skip_raceline='false',
           ctl='', log='', learn='false', prep='false', clear='0.30', kmax='1.25', alat='2.2', steer='0')
KEYS = queue.Queue()            # '' (Enter), 'y', 'r', 'q'
QUIT = threading.Event()
READY = threading.Event()
LOG = {'f': None}
ANSI = re.compile(r'\x1b\[[0-9;]*m')
LOCK = threading.Lock()
RESULT = {'rc': 0}              # 끝 코드(run.sh prep 이 성공 여부 확인): 0 정상, 2 레이스라인 실패, 3 주행 프로그램 종료


def on_int(*_):
    QUIT.set()


def out(s):
    """화면 + 로그 파일."""
    with LOCK:
        sys.stdout.write(s)
        sys.stdout.flush()
        f = LOG['f']
        if f is not None:
            f.write(ANSI.sub('', s))
            f.flush()


def say(s):
    out(f'\033[1;33m[bringup] {s}\033[0m\n')


def pump(p):
    """자식 출력 → 화면 + 로그. READY 줄을 보면 표시."""
    for raw in iter(p.stdout.readline, b''):
        line = raw.decode('utf-8', 'replace')
        if 'READY' in line:
            READY.set()
        out(line)


def start(cmd):
    say('실행: ' + ' '.join(cmd))
    env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='1')
    p = subprocess.Popen(cmd, start_new_session=True, stdin=subprocess.DEVNULL,   # Ctrl+C·키 입력은 bringup 만 받는다
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    threading.Thread(target=pump, args=(p,), daemon=True).start()
    return p


def stop(p, wait=15.0):
    """launch 는 launch 프로세스에만 SIGINT(노드 정리는 launch 가 한다. 그룹 전체에 보내면 노드가 두 번 받음),
    ros2 run 은 그룹 전체(ros2 run 껍데기는 자식에게 전달하지 않는다). 안 끝나면 SIGTERM → SIGKILL."""
    if p is None or p.poll() is not None:
        return
    try:
        if 'launch' in p.args:
            p.send_signal(signal.SIGINT)
        else:
            os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=wait)
    except subprocess.TimeoutExpired:
        say('응답 없음 → 강제 종료')
        try:
            os.killpg(p.pid, signal.SIGTERM)
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    except ProcessLookupError:
        pass


def kill_leftovers():
    """혹시 남은 우리 노드(launch 가 놓친 것)를 정리 — 12-02 실차에서 race.launch 가 안 꺼졌던 일 대비."""
    try:
        r = subprocess.run(['pgrep', '-f', 'lib/limo_race/'], capture_output=True, text=True)
        me = {os.getpid(), os.getppid()}
        pids = [int(x) for x in r.stdout.split() if int(x) not in me]
        for pid in pids:
            try:
                cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode()
            except OSError:
                continue
            if 'bringup' in cmd:
                continue
            os.kill(pid, signal.SIGKILL)
            say(f'남은 프로세스 정리: {cmd[:80]}')
    except Exception:
        pass


def key_reader(fd_iter):
    for line in fd_iter:
        k = line.strip().lower()
        if k in ('q', 'quit', 'exit'):
            QUIT.set()
        KEYS.put(k)


def stdin_keys():
    try:
        key_reader(iter(sys.stdin.readline, ''))
    except Exception:
        pass


def fifo_keys(path):
    """FIFO 를 읽기+쓰기로 열어 둔다(쓰는 쪽이 닫혀도 EOF 가 안 생김)."""
    if not os.path.exists(path):
        os.mkfifo(path)
    try:
        os.chmod(path, 0o666)
    except OSError:
        pass
    fd = os.open(path, os.O_RDWR)
    f = os.fdopen(fd, 'r', buffering=1, encoding='utf-8', errors='replace')
    key_reader(iter(f.readline, ''))


def next_key(procs=(), accept=('',), on_other=None, timeout=None):
    """accept 중 하나가 올 때까지. 종료(Ctrl+C/q) → 'quit', 감시 프로세스가 죽으면 'died'.
    timeout(s) 안에 아무 일도 없으면 TimeoutError."""
    t0 = time.time()
    while True:
        if timeout is not None and time.time() - t0 > timeout:
            raise TimeoutError
        if QUIT.is_set():
            return 'quit'
        for p in procs:
            if p.poll() is not None:
                return 'died'
        try:
            k = KEYS.get(timeout=0.1)
        except queue.Empty:
            continue
        if QUIT.is_set():
            return 'quit'
        if k in accept:
            return k
        if on_other is not None:
            on_other(k)


def call_save(n):
    import rclpy
    from std_srvs.srv import Trigger
    cli = n.create_client(Trigger, '/map_saver/save')
    try:
        if not cli.wait_for_service(timeout_sec=5.0):
            return False, '/map_saver/save 서비스 없음'
        fut = cli.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 150:
            rclpy.spin_once(n, timeout_sec=0.1)
        if not fut.done():
            return False, '저장 응답 없음'
        r = fut.result()
        return r.success, r.message
    finally:
        n.destroy_client(cli)


def send_go(n, pub):
    """go.py 와 같다: controller + local_planner 가 연결될 때까지(최대 3 s) 기다렸다가 0.5 s 동안 반복 발행."""
    import rclpy
    from std_msgs.msg import Empty
    t0 = time.time()
    while pub.get_subscription_count() < 2 and time.time() - t0 < 3.0:
        rclpy.spin_once(n, timeout_sec=0.01)
    if pub.get_subscription_count() == 0:
        say('출발 실패: controller 연결 없음')
        return False
    t1 = time.time()
    while time.time() - t1 < 0.5:
        pub.publish(Empty())
        rclpy.spin_once(n, timeout_sec=0.03)
    say(f'출발! (받는 노드 {pub.get_subscription_count()}개)')
    return True


def relocalize(pub, base, pub_reloc=None):
    """매핑 끝 자세(= 출발 pose)로 /initialpose → localizer 재초기화. 궤적이 없으면(제공 지도) 자동 재탐색."""
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import Empty
    tr = base + '_traj.csv'
    if not os.path.exists(tr):
        if pub_reloc is not None:
            pub_reloc.publish(Empty())
            say('재위치: 지금 위치 반경 1 m 에서 다시 찾는 중 → [위치] 확정 뜨면 Enter(출발 전) / 주행 중이면 자동 복귀')
        return
    x, y, th = common.read_traj(tr)[-1][:3]
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
    for _ in range(3):
        pub.publish(m)
        time.sleep(0.05)
    say(f'재위치: 출발 자세 ({x:.2f}, {y:.2f}, {math.degrees(th):.0f}°) 로 위치추정 다시 잡음')


def open_log(a, base):
    path = a['log'] or os.path.join(os.path.dirname(base), 'logs',
                                    f'{os.path.basename(base)}_{time.strftime("%m%d_%H%M%S")}.log')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    LOG['f'] = open(path, 'a', encoding='utf-8')
    return path


def main():
    _main()
    return RESULT['rc']          # console_scripts 가 sys.exit(main()) → 끝 코드


def _main():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Empty
    a = dict(DEF)
    a.update(ros_params(sys.argv[1:])[0])
    yes = lambda k: str(a[k]).lower() in ('true', '1', 'yes')     # noqa: E731
    signal.signal(signal.SIGINT, on_int)
    signal.signal(signal.SIGTERM, on_int)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)       # SSH 가 끊겨도 계속 (정지는 Ctrl+C / q / 조종기)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    base = common.map_base(a['map'])
    say(f'로그: {open_log(a, base)}')
    if sys.stdin is not None and sys.stdin.isatty():
        threading.Thread(target=stdin_keys, daemon=True).start()
    if a['ctl']:
        threading.Thread(target=fifo_keys, args=(a['ctl'],), daemon=True).start()
    n = rclpy.create_node('bringup')
    pub_go = n.create_publisher(Empty, '/race/go', 10)
    pub_init = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    pub_reloc = n.create_publisher(Empty, '/race/relocalize', 10)
    # 위치 확정 여부(localizer): 확정 전 Enter 는 출발 예약(READY 뒤 차를 옮기면 확정이 풀린다)
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool
    LOC = {'ok': None}
    n.create_subscription(Bool, '/race/loc_ok', lambda m: LOC.__setitem__('ok', bool(m.data)), QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    arg = lambda *ks: [f'{k}:={a[k]}' for k in ks]                  # noqa: E731
    relay = start(['ros2', 'run', 'limo_race', 'viz_relay']) if yes('viz') else None
    procs = []
    try:
        # ---------- 1) 매핑 ----------
        if not yes('skip_mapping'):
            mp = start(['ros2', 'launch', 'limo_race', 'mapping.launch.py', 'viz:=false']
                       + arg('robot', 'calib', 'map', 'sim', 'own_odom'))
            procs = [mp]
            say('매핑: 한 바퀴 돌고 출발점 근처(진행 방향 같게)에 세운 뒤 Enter → 지도 저장   (Ctrl+C = 종료)')
            while True:
                k = next_key(procs, ('',), lambda k: say('매핑 중: Enter = 저장, Ctrl+C = 종료'))
                if k == 'quit':
                    return
                if k == 'died':
                    say('매핑이 먼저 종료됨 → 중단')
                    return
                say('지도 저장 중 (루프 닫힘 보정)...')
                ok, msg = call_save(n)
                say(msg)
                warn = ok and msg.startswith('경고')
                if ok and not warn:
                    break
                if warn:
                    say('루프 보정 없이 저장됨 → 매핑 계속. 출발점 근처로 가서 Enter = 다시 저장, '
                        'y Enter = 지금 지도로 진행')
                    k = next_key(procs, ('', 'y'))
                    if k in ('quit', 'died'):
                        return
                    if k == 'y':
                        break
                    KEYS.put('')                # Enter → 바로 다시 저장
                else:
                    say('저장 실패 → 매핑 계속. Enter = 다시 저장, Ctrl+C = 종료')
            stop(mp)
            procs = []
        elif not os.path.exists(base + '.yaml'):
            say(f'지도 없음: {base}.yaml')
            RESULT['rc'] = 2
            return
        # ---------- 2) global path ----------
        if not (yes('skip_raceline') and os.path.exists(base + '_raceline.csv')):
            ms = start(['ros2', 'run', 'limo_race', 'map_server', '--ros-args', '-p', f'map:={a["map"]}'])
            rg = start(['ros2', 'run', 'limo_race', 'raceline_generator', '--ros-args', '-p', f'map:={a["map"]}',
                        '-p', 'stay:=false', '-p', f'clear:={float(a["clear"])}', '-p', f'kmax:={float(a["kmax"])}'])
            procs = [ms, rg]
            while rg.poll() is None:
                if QUIT.is_set():
                    say('중단')
                    return
                time.sleep(0.1)
            stop(ms)
            procs = []
            if rg.returncode != 0 or not os.path.exists(base + '_raceline.csv'):
                say('레이스라인 생성 실패 → 종료 (지도는 저장됨: ' + base + '.yaml)')
                RESULT['rc'] = 2
                return
        if yes('prep'):
            say('레이스라인 준비 끝: ' + base + '_raceline.csv')
            return
        # ---------- 3) 주행 ----------
        while not KEYS.empty():                 # 준비 중에 눌린 Enter 로 바로 출발하지 않게
            KEYS.get_nowait()
        READY.clear()
        rc = start(['ros2', 'launch', 'limo_race', 'race.launch.py', 'viz:=false']
                   + arg('robot', 'calib', 'map', 'vmax', 'sim', 'own_odom', 'lite', 'slow', 'global_only', 'learn', 'clear', 'alat', 'steer'))
        procs = [rc]
        if os.path.exists(base + '_traj.csv'):
            say('주행 준비 중... READY 뜨면 Enter = 출발   (r Enter = 재위치, Ctrl+C = 정지)')
        else:
            say('주행 준비 중... 로봇을 출발 위치에 주행 방향으로 놓기 → [위치] 확정 + READY 뜨면 Enter = 출발   '
                '(조종기 SWB 가운데 = 일시정지, 위 = 재출발, Ctrl+C = 정지)')
        went = False
        reserved = False                # READY 전에 Enter = 출발 예약
        t_wait = time.time()
        t_note = t_wait
        prev_ready = False
        while True:
            rclpy.spin_once(n, timeout_sec=0.0)
            ready = READY.is_set() and LOC['ok'] is not False      # loc_ok 를 안 내는 경우(매핑 궤적 시작)는 READY 만
            if ready != prev_ready:
                prev_ready = ready
                t_wait = t_note = time.time()
            if not went and ready and reserved:
                went = send_go(n, pub_go)
                reserved = not went
            if not went and not ready and time.time() - t_note > 5.0:
                t_note = time.time()
                say(f'[대기] 위치 찾는 중 {time.time() - t_wait:.0f} s' + (' (출발 예약됨)' if reserved else ''))
            try:
                k = next_key(procs, ('', 'r'), timeout=0.5)
            except TimeoutError:
                continue
            rclpy.spin_once(n, timeout_sec=0.0)
            ready = READY.is_set() and LOC['ok'] is not False
            if k == 'quit':
                say('정지')
                return
            if k == 'died':
                say('주행 프로그램이 종료됨')
                RESULT['rc'] = 3
                return
            if k == 'r':
                relocalize(pub_init, base, pub_reloc)
            elif went:
                say('주행 중: Ctrl+C = 정지, r Enter = 재위치')
            elif not ready:
                if not reserved:
                    reserved = True
                    say('[출발 예약] 위치가 확정돼 READY 가 뜨는 즉시 출발한다 (취소: Ctrl+C)')
            else:
                went = send_go(n, pub_go)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # 정리 중 또 눌러도 끊기지 않게
        for p in reversed(procs):
            stop(p)
        stop(relay)
        kill_leftovers()
        say('종료')
        n.destroy_node()
        rclpy.try_shutdown()
        if a['ctl']:
            try:
                os.unlink(a['ctl'])
            except OSError:
                pass


if __name__ == '__main__':
    sys.exit(main())

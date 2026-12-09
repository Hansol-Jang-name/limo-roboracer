#!/bin/bash
# 명령 한 줄로 주행까지: 드라이버(로봇 호스트) + 우리 컨테이너 + bringup(매핑 → 레이스라인 → 주행).
#   bash ~/Documents/limo-roboracer/scripts/real/run.sh            # 매핑부터 (Q1)
#   bash ~/Documents/limo-roboracer/scripts/real/run.sh skip       # 저장한 지도·레이스라인으로 바로 주행 준비 (Q2·Q3)
#   bash ~/Documents/limo-roboracer/scripts/real/run.sh given /경로/지도.yaml   # 제공 지도(기말): 매핑 없음, 레이스라인 LIMO 에서 생성,
#        출발 위치 자동 찾기(로봇을 놓으면 '[위치] 확정' → READY 뒤 Enter = 출발). 조종기 SWB 가운데 = 일시정지, 위로 = 재출발
#        지도 옆에 이름_raceline.csv 가 있으면 그걸 쓴다(연습용: 열린 방은 궤적 없이 레이스라인이 불안정). 없으면 LIMO 에서 생성
#   bash .../run.sh export 이름    # (연습) 매핑한 지도를 '제공 지도'처럼: pgm/yaml(+레이스라인)만 maps/given/이름g.* 로 (궤적 빼고)
#   인자(순서 무관): skip | 지도이름(기본 t1) | 속도(기본 1.0) | viz(노트북 RViz 중계) | 키:=값(bringup 인자 그대로, 예 lite:=false)
#   bash .../run.sh off        # 주행 정지 + 드라이버까지 종료(실습 끝, teardown 전)
# 키: Enter = 다음(매핑 끝·저장 / READY 뒤 출발), y Enter = 저장 경고 무시하고 진행, r Enter = 재위치, Ctrl+C = 정지·종료
# SSH 가 끊겨도 드라이버·주행은 계속된다 → 다시 접속해서 같은 명령(run.sh)을 치면 이어서 본다(Ctrl+C 로 정지 가능).
# 처음 한 번은 setup.sh 로 컨테이너를 만들어 둬야 한다. 로봇 호스트 파일은 건드리지 않는다(로그·FIFO 는 코드 폴더 안).
#
# 시뮬 시험용 환경변수: LIMO_CONTAINER(기본 limo_race), SUDO(기본 sudo, 빈 값 = 안 씀), NO_DRIVER=1, LIMO_ENV(컨테이너 추가 export)
CODE=$(cd "$(dirname "$0")/../.." && pwd)
C=${LIMO_CONTAINER:-limo_race}
SUDO=${SUDO-sudo}
ROBOT=${LIMO_ROBOT:-limo_pro}
MAP=t1; V=1.0; SKIP=false; VIZ=false; OFF=""; EXTRA=""; GIVEN=""; EXPORT=""; GYAML=""
for a in "$@"; do
  case "$a" in
    skip) SKIP=true;;
    given) GIVEN=1;;
    export) EXPORT=1;;
    *.yaml) GIVEN=1; GYAML=$a;;
    off) OFF=1;;
    viz) VIZ=true;;
    *:=*) EXTRA="$EXTRA $a";;
    [0-9]*|.[0-9]*) V=$a;;
    *) MAP=$a;;
  esac
done
RUN=$CODE/.run
mkdir -p "$RUN"
CTL=$RUN/ctl
Y='\033[1;36m'; N='\033[0m'
say() { echo -e "${Y}[run] $*${N}"; }
ENV="source /opt/ros/humble/setup.bash; [ -f /opt/limo_ws/install/setup.bash ] && source /opt/limo_ws/install/setup.bash; cd $CODE && source install/setup.bash; ${LIMO_ENV:-true}"
dexec() { $SUDO docker exec "$C" bash -c "$ENV; $*"; }
running() { $SUDO docker exec "$C" pgrep -f "lib/limo_race/bringup" >/dev/null 2>&1; }
send() { timeout 3 bash -c "printf '%s\n' \"\$1\" > \"\$2\"" _ "$1" "$CTL" 2>/dev/null; }
driver_up() { pgrep -f "limo_ackerman_base|limo_base_node" >/dev/null; }

# ---------- 0) 컨테이너 ----------
if ! $SUDO docker ps --format '{{.Names}}' | grep -qx "$C"; then
  if $SUDO docker ps -a --format '{{.Names}}' | grep -qx "$C"; then
    say "컨테이너 $C 다시 켬"; $SUDO docker start "$C" >/dev/null || exit 1
  else
    say "컨테이너 $C 없음 → 먼저: bash $CODE/scripts/real/setup.sh $ROBOT"; exit 1
  fi
fi

# ---------- off: 전부 정지 ----------
if [ -n "$OFF" ]; then
  if running; then say "주행 정지"; send q; for _ in $(seq 30); do running || break; sleep 1; done; fi
  $SUDO docker exec "$C" pkill -9 -f "lib/limo_race/" 2>/dev/null
  if [ -z "$NO_DRIVER" ] && driver_up; then
    say "드라이버 종료"; pkill -INT -f "pro_driver.launch.py"; sleep 5
    pkill -9 -f "pro_driver.launch.py|limo_ackerman_base|ydlidar_ros2_driver_node|ekf_node|robot_state_publisher" 2>/dev/null
  fi
  say "끝"; exit 0
fi

# ---------- export: 매핑 지도 → 제공 지도 흉내(연습) ----------
if [ -n "$EXPORT" ]; then
  S=$CODE/maps/real/$MAP; G=$CODE/maps/given
  [ -f "$S.yaml" ] || { say "지도 없음: $S.yaml (먼저 매핑)"; exit 1; }
  $SUDO docker exec "$C" bash -c "mkdir -p $G && cp $S.pgm $G/${MAP}g.pgm && python3 -c \"
import yaml; y=yaml.safe_load(open('$S.yaml')); y['image']='${MAP}g.pgm'; yaml.safe_dump(y, open('$G/${MAP}g.yaml','w'), sort_keys=False)\" \
    && { [ ! -f ${S}_raceline.csv ] || cp ${S}_raceline.csv $G/${MAP}g_raceline.csv; }" || { say "내보내기 실패"; exit 1; }
  say "제공 지도 흉내: $G/${MAP}g.yaml $( [ -f ${S}_raceline.csv ] && echo '+ 레이스라인(매핑 궤적으로 만든 것)')  (궤적 없음)"
  say "연습 시작:  ~/Documents/race given $G/${MAP}g.yaml"
  exit 0
fi

# ---------- 보기 + 키 전달 (이미 돌고 있으면 여기로 바로) ----------
attach() {
  local LOGF; LOGF=$(cat "$RUN/log" 2>/dev/null)
  say "Enter = 다음/출발,  y Enter = 그 지도로 진행,  r Enter = 재위치,  Ctrl+C = 정지·종료,  조종기 SWB 가운데 = 일시정지 / 위 = 재출발   (로그 $LOGF)"
  tail -n 40 -F "$LOGF" 2>/dev/null &
  TAIL=$!
  stopall() {
    trap '' INT
    echo; say "정지 중..."; send q
    for _ in $(seq 40); do running || break; sleep 0.5; done
    running && { say "응답 없음 → 강제 종료"; $SUDO docker exec "$C" pkill -9 -f "lib/limo_race/"; }
    sleep 1; kill $TAIL 2>/dev/null
    if [ -n "$GIVEN" ]; then say "정지 완료. 다시 달리려면: 같은 명령(race given ...) 다시   (끌 때: race off)"
    else say "정지 완료. 다시 달리려면: bash $0 skip   (드라이버는 켜져 있음, 끌 때: bash $0 off)"; fi
    exit 0
  }
  trap stopall INT TERM
  trap 'kill $TAIL 2>/dev/null; exit 0' HUP          # SSH 끊김: 주행은 계속, 보기만 끝
  local n=0
  while true; do
    if read -r -t 1 k; then
      send "$k"
    elif [ $? -le 128 ]; then                          # 입력이 끝남(EOF)
      sleep 1
    fi
    n=$((n + 1))
    if [ $((n % 3)) -eq 0 ] && ! running; then
      sleep 1; kill $TAIL 2>/dev/null; say "bringup 종료됨"; exit 0
    fi
  done
}
if running; then say "실행 중인 주행에 다시 연결"; attach; fi

# ---------- 1) 드라이버 (로봇 호스트, SSH 가 끊겨도 계속) ----------
if [ -z "$NO_DRIVER" ]; then
  if [ "$ROBOT" = limo1 ]; then
    say "LIMO1: 드라이버는 조교 컨테이너에서 따로 실행(공지 참고)"
  elif driver_up; then
    say "드라이버 이미 실행 중"
  else
    say "드라이버 시작 (로그 $RUN/driver.log)"
    setsid nohup bash -c "export ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source \$HOME/wego_ws/install/setup.bash; exec ros2 launch $CODE/scripts/real/pro_driver.launch.py" \
      > "$RUN/driver.log" 2>&1 < /dev/null &
  fi
  say "센서 대기 (/scan, /odom)..."
  if ! dexec "python3 scripts/real/wait_topics.py --robot $ROBOT --timeout 40"; then
    say "센서가 안 들어옴 → 드라이버 로그 마지막 줄:"; tail -n 8 "$RUN/driver.log"
    say "다시 시도: bash $0 off 후 bash $0 $*"; exit 1
  fi
fi

# ---------- 1.5) 제공 지도: maps/real/이름 으로 복사(궤적·레이스라인 없이 = 시험 조건) ----------
SKIPMAP=$SKIP; SKIPRL=$SKIP
if [ -n "$GIVEN" ]; then
  SKIPMAP=true; SKIPRL=false
  if [ -n "$GYAML" ]; then
    GYAML=$(readlink -f "$GYAML")
    [ -f "$GYAML" ] || { say "지도 파일 없음: $GYAML"; exit 1; }
    MAP=$(basename "$GYAML" .yaml)
    IMG=$(python3 -c "import yaml,sys,os; y=yaml.safe_load(open(sys.argv[1])); p=y['image']; print(p if os.path.isabs(p) else os.path.join(os.path.dirname(sys.argv[1]), p))" "$GYAML")
    [ -f "$IMG" ] || { say "지도 이미지 없음: $IMG"; exit 1; }
    D=$CODE/maps/real
    $SUDO docker exec "$C" bash -c "mkdir -p $D && cp '$IMG' $D/$MAP.pgm && python3 -c \"
import yaml; y=yaml.safe_load(open('$GYAML')); y['image']='$MAP.pgm'; yaml.safe_dump(y, open('$D/$MAP.yaml','w'), sort_keys=False)\" \
      && rm -f $D/${MAP}_traj.csv $D/${MAP}_raceline.csv $D/${MAP}_raceline.png" || { say "지도 복사 실패"; exit 1; }
    GL="${GYAML%.yaml}_raceline.csv"
    if [ -f "$GL" ]; then          # 연습: 함께 준 레이스라인 사용(시험은 pgm/yaml 만 → LIMO 에서 생성)
      $SUDO docker exec "$C" cp "$GL" $D/${MAP}_raceline.csv && SKIPRL=true
      say "제공 지도 → $D/$MAP.yaml + 함께 있던 레이스라인 사용(연습)"
    else
      say "제공 지도 → $D/$MAP.yaml (궤적·레이스라인 없음, LIMO 에서 생성)"
    fi
  fi
fi

# ---------- 2) bringup (컨테이너 안, SSH 와 무관하게 계속) ----------
LOGF=$CODE/maps/real/logs/${MAP}_$(date +%m%d_%H%M%S).log
$SUDO docker exec "$C" bash -c "mkdir -p '$(dirname "$LOGF")' && : > '$LOGF'"     # 지도 폴더 주인이 컨테이너 계정일 수 있음
echo "$LOGF" > "$RUN/log"
rm -f "$CTL"
$SUDO docker exec -d "$C" bash -c "$ENV; exec ros2 run limo_race bringup robot:=$ROBOT map:=$MAP vmax:=$V \
  skip_mapping:=$SKIPMAP skip_raceline:=$SKIPRL viz:=$VIZ ctl:=$CTL log:=$LOGF $EXTRA > /dev/null 2>&1"
for _ in $(seq 20); do [ -p "$CTL" ] && break; sleep 0.5; done
[ -p "$CTL" ] || { say "bringup 이 시작되지 않음 → 로그:"; tail -n 20 "$LOGF"; exit 1; }
attach

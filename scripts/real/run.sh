#!/bin/bash
# ~/Documents/race (setup.sh 가 만듦) = 이 파일. 드라이버(로봇 호스트) + 우리 컨테이너 + bringup 을 명령 한 줄로.
#
#   race given 이름|경로.yaml   경기: 제공 지도로 주행(매핑 없음). maps/given/이름.yaml. 레이스라인은 LIMO 에서 생성
#                               (go.sh/prep 이 미리 만든 게 있고 지도가 같으면 그대로 사용) → 차를 놓으면 '[위치] 확정'
#                               → READY → Enter = 출발 (READY 전 Enter = 출발 예약). SWB 가운데 = 정지·재위치, 위 = 재출발
#   race map 이름               연습: 매핑 → Enter 저장 → 레이스라인 → maps/given/이름g 로 내보내고 끝 → race given 이름g
#   race prep 이름              maps/given/이름 레이스라인 미리 만들기(go.sh 가 자동으로 함)
#   race drv                    드라이버만 화면에 띄우기(점검 줄 포함). Ctrl+C = 드라이버 종료
#   race log                    마지막 주행 요약
#   race rviz                   로봇 화면에 RViz(다른 창에서, race given 실행 중에): 위치 눈으로 확인, 틀리면 2D Pose Estimate
#   race off                    주행 정지 + 드라이버까지 종료
#   (예전 방식) race 이름 = 매핑부터 주행까지, race skip 이름 = 저장 지도로 주행
#   덧붙이는 인자(순서 무관): 속도(기본 1.0) | fresh(제공 지도 레이스라인을 무시하고 새로 생성) | viz | 키:=값(bringup 인자, 예 learn:=true = 조향 자동보정 켬, 기본 끔)
#     커브 감속: alat:=1.2(횡가속 m/s², 기본 2.2 = 감속 거의 없음)
#     조향 배율: steer:=0.68(보정 파일 0.725 대신, 작을수록 커브에서 더 꺾음. 기본 0 = 보정 파일 값)
#     레이스라인: clear:=(벽 여유, 기본 0.30) kmax:=(곡률 한도, 기본 1.25). 다른 값을 붙이면(예 clear:=0.22 kmax:=1.7) 레이스라인 새로 생성 + 플래너 벽 여유도 같이
#     감속: slow:=false(벽·장애물 가까운 곳 감속 끔, 기본 켬)
# 키: Enter = 다음(매핑 끝 저장 / 출발), y Enter = 저장 경고 무시, r Enter = 재위치, Ctrl+C = 정지·종료(요약 출력)
# SSH·창이 닫혀도 드라이버·주행은 계속된다 → 같은 명령을 다시 치면 이어서 본다. 로봇 호스트 파일은 건드리지 않는다.
# 시뮬 시험용 환경변수: LIMO_CONTAINER(기본 limo_race), SUDO(기본 sudo, 빈 값 = 안 씀), NO_DRIVER=1, LIMO_ENV(컨테이너 추가 export)
CODE=$(cd "$(dirname "$0")/../.." && pwd)
C=${LIMO_CONTAINER:-limo_race}
SUDO=${SUDO-sudo}
ROBOT=${LIMO_ROBOT:-limo_pro}
# 통신 설정 고정: 로그인 메뉴가 다른 값을 넣어 둬도(2026-12-12 ROS_DOMAIN_ID=6) 드라이버·컨테이너와 같게
export ROS_DOMAIN_ID=${LIMO_DOMAIN:-0} ROS_LOCALHOST_ONLY=${LIMO_LOCALHOST:-1}
CMD=""; MAP=t1; V=1.0; VIZ=false; EXTRA=""; GYAML=""; FRESH=""
for a in "$@"; do
  case "$a" in
    given|map|prep|drv|log|off|export|skip|rviz) [ -z "$CMD" ] && CMD=$a || MAP=$a;;
    fresh) FRESH=1;;
    viz) VIZ=true;;
    *:=*) EXTRA="$EXTRA $a";;
    *.yaml) GYAML=$a;;
    [0-9]*|.[0-9]*) V=$a;;
    *) MAP=$a;;
  esac
done
[ -n "$GYAML" ] && [ -z "$CMD" ] && CMD=given
RUN=$CODE/.run
mkdir -p "$RUN" 2>/dev/null || { $SUDO mkdir -p "$RUN"; $SUDO chown "$(id -u):$(id -g)" "$RUN"; }
CTL=$RUN/ctl
DLOG=$RUN/driver.log
CY='\033[1;36m'; CR='\033[1;31m'; CN='\033[0m'
say() { echo -e "${CY}[run] $*${CN}"; }
err() { echo -e "${CR}[run] $*${CN}"; }
ENV="source /opt/ros/humble/setup.bash; [ -f /opt/limo_ws/install/setup.bash ] && source /opt/limo_ws/install/setup.bash; cd $CODE && source install/setup.bash; ${LIMO_ENV:-true}"
dexec() { $SUDO docker exec "$C" bash -c "$ENV; $*"; }
running() { $SUDO docker exec "$C" pgrep -f "lib/limo_race/bringup" >/dev/null 2>&1; }
send() { timeout 3 bash -c "printf '%s\n' \"\$1\" > \"\$2\"" _ "$1" "$CTL" 2>/dev/null; }
DRV_PAT="pro_driver.launch.py|teleop_launch.py|limo_ackerman_base|limo_base_node|ydlidar_ros2_driver_node|ekf_node|robot_state_publisher|joint_state_publisher"
driver_up() { pgrep -f "limo_ackerman_base|limo_base_node" >/dev/null; }
mcp() { cp "$@" 2>/dev/null || $SUDO cp "$@"; }        # 예전 컨테이너가 root 로 만든 폴더 대비
mrm() { rm -f "$@" 2>/dev/null || $SUDO rm -f "$@"; }
summary() {         # 마지막 주행 로그 요약
  local f; f=$(cat "$RUN/log" 2>/dev/null)
  [ -f "$f" ] && python3 "$CODE/scripts/real/log_summary.py" "$f"
}

# ---------- 0) 컨테이너 ----------
need_container() {
  if ! $SUDO docker ps --format '{{.Names}}' | grep -qx "$C"; then
    if $SUDO docker ps -a --format '{{.Names}}' | grep -qx "$C"; then
      say "컨테이너 $C 다시 켬"; $SUDO docker start "$C" >/dev/null || exit 1
    else
      err "컨테이너 $C 없음 → 먼저 준비(go.sh) 또는: bash $CODE/scripts/real/setup.sh $ROBOT"; exit 1
    fi
  fi
}

# ---------- 드라이버 ----------
stop_driver() {
  pgrep -f "$DRV_PAT" >/dev/null || return 0
  pkill -INT -f "pro_driver.launch.py|teleop_launch.py" 2>/dev/null; sleep 3
  pkill -9 -f "$DRV_PAT" 2>/dev/null; $SUDO pkill -9 -f "$DRV_PAT" 2>/dev/null
  sleep 1
}
start_driver() {
  stop_driver            # 남은 드라이버(다른 설정·다른 사람)가 시리얼 포트를 잡고 있으면 새 드라이버가 못 연다
  say "드라이버 시작 (로그 $DLOG)"
  setsid nohup bash -c "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY; \
    source /opt/ros/humble/setup.bash; source \$HOME/wego_ws/install/setup.bash; \
    exec ros2 launch $CODE/scripts/real/pro_driver.launch.py" > "$DLOG" 2>&1 < /dev/null &
}
check_sensors() {       # $1 = 기다릴 최대 시간(s). 점검 줄 출력, 성공이면 0
  dexec "python3 scripts/real/wait_topics.py --robot $ROBOT --timeout $1"
}
ensure_driver() {
  [ "$NO_DRIVER" = check ] && { check_sensors 20; return; }     # 시뮬 시험: 드라이버는 이미 있음, 점검만
  [ -n "$NO_DRIVER" ] && return 0
  if [ "$ROBOT" = limo1 ]; then say "LIMO1: 드라이버는 조교 컨테이너에서 따로 실행(공지 참고)"; check_sensors 40; return; fi
  if driver_up; then
    say "드라이버 이미 실행 중 → 점검"
    check_sensors 10 && return 0
    say "센서가 안 들어옴 → 드라이버 다시 시작"
  fi
  start_driver
  say "센서 대기 (최대 40 s)..."
  if ! check_sensors 40; then
    err "드라이버 로그 마지막 줄:"; grep -v "^$" "$DLOG" | tail -n 10
    err "해결 후 같은 명령 다시 (드라이버만 보기: ~/Documents/race drv)"; exit 1
  fi
}

# ---------- 제공 지도 → maps/real/이름 ----------
given_src() {           # 이름|경로 → 제공 지도 yaml 절대경로
  local g=$1
  case "$g" in */*|*.yaml) ;; *) g=$CODE/maps/given/$g.yaml;; esac
  [ -f "$g" ] || [ -f "$g.yaml" ] && { [ -f "$g" ] || g=$g.yaml; readlink -f "$g"; return 0; }
  return 1
}
copy_given() {          # $1 = yaml. MAP, SKIPRL 설정. 지도·이미지 복사, 미리 만든 레이스라인 확인
  local Y=$1 IMG D H
  MAP=$(basename "$Y" .yaml)
  IMG=$(python3 -c "import yaml,sys,os; y=yaml.safe_load(open(sys.argv[1])); p=str(y['image']); print(p if os.path.isabs(p) else os.path.join(os.path.dirname(sys.argv[1]), p))" "$Y") \
    || { err "지도 yaml 을 못 읽음: $Y"; exit 1; }
  [ -f "$IMG" ] || { err "지도 이미지 없음: $IMG (yaml 의 image: 확인)"; exit 1; }
  D=$CODE/maps/real
  mkdir -p "$D" 2>/dev/null || $SUDO mkdir -p "$D"
  # 레이스라인 조절값(clear:= kmax:=)을 붙이면 그 값으로 만든 레이스라인만 재사용(기본값과 같은 값은 안 붙인 것과 같다)
  RLOPT=$(printf '%s\n' $EXTRA | grep -E '^(clear|kmax):=' | grep -vE '^(clear:=0?\.30?|kmax:=1\.250?)$' | sort | tr '\n' ' ')
  # RLDEF: 레이스라인 기본값이 바뀌면 예전 기본값으로 미리 만든 레이스라인을 재사용하지 않게
  RLDEF="clear0.30_kmax1.25"
  H=$( { cat "$Y" "$IMG"; echo "$RLDEF"; [ -n "$RLOPT" ] && echo "$RLOPT"; } | md5sum | cut -c1-32)
  SKIPRL=false
  if [ -z "$FRESH" ] && [ -f "$D/${MAP}_raceline.csv" ] && [ -f "$D/$MAP.yaml" ] && [ "$(cat "$D/${MAP}_raceline.src" 2>/dev/null)" = "$H" ]; then
    SKIPRL=true; say "제공 지도 $MAP: 미리 만든 레이스라인 사용(지도 동일)"; return 0
  fi
  # 원본(어디에 있든) → .run/gsrc 로 복사 → 컨테이너에서 표준 형식(P5, 0/205/254, 각도 0)으로 변환해 maps/real/이름
  local S=$RUN/gsrc
  rm -rf "$S" 2>/dev/null || $SUDO rm -rf "$S"; mkdir -p "$S"
  cp "$IMG" "$S/" && python3 -c "
import yaml,sys,os; y=yaml.safe_load(open(sys.argv[1])); y['image']=os.path.basename(sys.argv[2])
yaml.safe_dump(y, open(sys.argv[3],'w'), sort_keys=False)" "$Y" "$IMG" "$S/src.yaml" || { err "지도 복사 실패"; exit 1; }
  mrm "$D/${MAP}_traj.csv" "$D/${MAP}_raceline.csv" "$D/${MAP}_raceline.png" "$D/${MAP}_raceline.src"
  dexec "python3 scripts/real/norm_map.py $S/src.yaml $D/$MAP" || { err "지도 변환 실패: $Y"; exit 1; }
  local GL="${Y%.yaml}_raceline.csv"
  if [ -z "$FRESH" ] && [ -z "$RLOPT" ] && [ -f "$GL" ]; then          # 연습: 매핑 궤적으로 만든 레이스라인을 같이 준 경우
    mcp "$GL" "$D/${MAP}_raceline.csv" && SKIPRL=true
    say "제공 지도 → $D/$MAP.yaml + 함께 있던 레이스라인 사용(연습. 새로 만들려면 fresh)"
  else
    say "제공 지도 → $D/$MAP.yaml (궤적 없음, 레이스라인 LIMO 에서 생성)"
  fi
  echo "$H" > "$RUN/src" && mcp "$RUN/src" "$D/${MAP}_raceline.src"   # 레이스라인 csv 는 이 지도로 만든 것만 남는다
}

# ---------- bringup 보기 + 키 전달 ----------
attach() {              # bringup 이 끝나면 돌아온다(0 = 정상 끝, 1 = Ctrl+C 로 정지)
  local LOGF; LOGF=$(cat "$RUN/log" 2>/dev/null)
  say "Enter = 다음/출발,  r Enter = 재위치,  Ctrl+C = 정지·종료,  조종기 SWB 가운데 = 정지 / 위 = 재출발   (로그 $LOGF)"
  tail -n 40 -F "$LOGF" 2>/dev/null &
  TAIL=$!
  STOPPED=""
  trap 'STOPPED=1' INT TERM
  trap 'kill $TAIL 2>/dev/null; exit 0' HUP          # 창이 닫힘: 주행은 계속, 보기만 끝
  local n=0
  while [ -z "$STOPPED" ]; do
    if read -r -t 1 k; then
      send "$k"
    elif [ $? -le 128 ]; then sleep 1; fi           # 입력이 끝남(EOF)
    n=$((n + 1))
    if [ $((n % 3)) -eq 0 ] && ! running; then sleep 1; kill $TAIL 2>/dev/null; trap - INT TERM; return 0; fi
  done
  trap '' INT
  echo; say "정지 중..."; send q
  for _ in $(seq 40); do running || break; sleep 0.5; done
  running && { say "응답 없음 → 강제 종료"; $SUDO docker exec "$C" pkill -9 -f "lib/limo_race/"; }
  sleep 1; kill $TAIL 2>/dev/null
  trap - INT TERM
  return 1
}
start_bringup() {       # $@ = bringup 추가 인자. 로그 파일·FIFO 준비 후 컨테이너에서 실행
  LOGF=$CODE/maps/real/logs/${MAP}_$(date +%m%d_%H%M%S).log
  $SUDO docker exec "$C" bash -c "mkdir -p '$(dirname "$LOGF")' && : > '$LOGF'"
  echo "$LOGF" > "$RUN/log"
  rm -f "$CTL" 2>/dev/null || $SUDO rm -f "$CTL"
  $SUDO docker exec -d "$C" bash -c "$ENV; exec ros2 run limo_race bringup robot:=$ROBOT map:=$MAP vmax:=$V \
    viz:=$VIZ ctl:=$CTL log:=$LOGF $* $EXTRA > /dev/null 2>&1"
  for _ in $(seq 20); do [ -p "$CTL" ] && break; sleep 0.5; done
  [ -p "$CTL" ] || { err "bringup 이 시작되지 않음 → 로그:"; tail -n 20 "$LOGF"; exit 1; }
}
run_and_watch() {       # 주행 bringup 실행 → 보기 → 끝나면 요약
  start_bringup "$@"
  attach
  local r=$?
  say "주행 요약:"; summary
  if [ "$CMD" = given ]; then say "다시 달리려면 같은 명령(race given $MAP ...),  끌 때: ~/Documents/race off"
  else say "다시 달리려면: ~/Documents/race skip $MAP,  끌 때: ~/Documents/race off"; fi
  return $r
}

case "$CMD" in
  rviz)
    # 로봇 호스트의 rviz2 로 띄운다(우리 이미지엔 없음). 호스트 설정 파일은 안 건드리고 이 창에서만 환경을 맞춘다.
    unset FASTRTPS_DEFAULT_PROFILES_FILE
    source /opt/ros/humble/setup.bash 2>/dev/null
    command -v rviz2 >/dev/null || { err "이 로봇엔 rviz2 가 없다 → RViz 없이 자동 위치 찾기만 사용"; exit 1; }
    [ -n "$DISPLAY" ] || export DISPLAY=:0
    say "RViz 켬 (도메인 $ROS_DOMAIN_ID, localhost $ROS_LOCALHOST_ONLY). 지도는 race given 이 실행 중이어야 보인다"
    say "라이다 빨간 점이 지도 벽과 겹치면 그대로. 어긋나면 위쪽 '2D Pose Estimate' → 차 위치 클릭 → 달릴 방향으로 끌기"
    say "확인 끝나면 RViz 창 닫기(Jetson CPU 확보) → 주행 창에서 Enter"
    rviz2 -d "$CODE/config/rviz/real.rviz" > "$RUN/rviz.log" 2>&1
    r=$?
    [ $r -ne 0 ] && { err "rviz2 종료 코드 $r. 마지막 로그:"; tail -5 "$RUN/rviz.log"; }
    say "RViz 닫힘"; exit 0;;
  off)
    if $SUDO docker ps --format '{{.Names}}' | grep -qx "$C" && running; then say "주행 정지"; send q; for _ in $(seq 30); do running || break; sleep 1; done; fi
    $SUDO docker exec "$C" pkill -9 -f "lib/limo_race/" 2>/dev/null
    [ -z "$NO_DRIVER" ] && driver_up && { say "드라이버 종료"; stop_driver; }
    say "끝"; exit 0;;
  log)
    f=$(cat "$RUN/log" 2>/dev/null); [ -n "$GYAML" ] && f=$GYAML
    [ -f "$f" ] || { err "로그 없음"; exit 1; }
    python3 "$CODE/scripts/real/log_summary.py" "$f"; exit 0;;
  drv)
    need_container
    start_driver
    tail -n +1 -F "$DLOG" &
    TAIL=$!
    trap 'echo; say "드라이버 종료"; kill $TAIL 2>/dev/null; stop_driver; exit 0' INT TERM
    sleep 3; check_sensors 30 || err "위 [점검] 문제를 확인 (로그는 계속 보임, Ctrl+C = 드라이버 종료)"
    say "드라이버 켜 둔 채로 다른 창에서: ~/Documents/race given 지도이름   (이 창 Ctrl+C = 드라이버 종료)"
    wait $TAIL; exit 0;;
  export)
    need_container
    S=$CODE/maps/real/$MAP; G=$CODE/maps/given
    [ -f "$S.yaml" ] || { err "지도 없음: $S.yaml (먼저 매핑)"; exit 1; }
    mkdir -p "$G" 2>/dev/null || $SUDO mkdir -p "$G"
    mcp "$S.pgm" "$G/${MAP}g.pgm" && python3 -c "
import yaml,sys; y=yaml.safe_load(open(sys.argv[1])); y['image']=sys.argv[2]
yaml.safe_dump(y, open(sys.argv[3],'w'), sort_keys=False)" "$S.yaml" "${MAP}g.pgm" "$RUN/exp.yaml" && mcp "$RUN/exp.yaml" "$G/${MAP}g.yaml" \
      || { err "내보내기 실패"; exit 1; }
    [ -f "${S}_raceline.csv" ] && mcp "${S}_raceline.csv" "$G/${MAP}g_raceline.csv"
    say "제공 지도 흉내: $G/${MAP}g.yaml $( [ -f "${S}_raceline.csv" ] && echo '+ 레이스라인(매핑 궤적으로 만든 것)')"
    say "연습:  ~/Documents/race given ${MAP}g     (지도만으로 레이스라인 생성 시험: ~/Documents/race given ${MAP}g fresh)"
    exit 0;;
esac

need_container
if running; then say "실행 중인 주행에 다시 연결"; attach; say "주행 요약:"; summary; exit 0; fi

case "$CMD" in
  prep)
    Y=$(given_src "${GYAML:-$MAP}") || { err "제공 지도 없음: ${GYAML:-$MAP} (maps/given/이름.yaml)"; exit 1; }
    copy_given "$Y"
    [ "$SKIPRL" = true ] && exit 0
    say "레이스라인 생성: $MAP (Jetson 에서 1분 안팎)"
    LOGF=$CODE/maps/real/logs/${MAP}_prep_$(date +%m%d_%H%M%S).log
    dexec "mkdir -p '$(dirname "$LOGF")'; ros2 run limo_race bringup robot:=$ROBOT map:=$MAP skip_mapping:=true skip_raceline:=false \
      prep:=true viz:=false log:=$LOGF $EXTRA" < /dev/null | grep -E "QP|길이|곡률|경고|실패|준비 끝|출발선|고리"
    if [ -f "$CODE/maps/real/${MAP}_raceline.csv" ]; then say "레이스라인 준비됨: $MAP"; exit 0; fi
    err "레이스라인 생성 실패: 로그 $LOGF"; exit 1;;
  given)
    Y=$(given_src "${GYAML:-$MAP}") || { err "제공 지도 없음: ${GYAML:-$MAP} (maps/given/이름.yaml 또는 경로.yaml)"; exit 1; }
    ensure_driver
    copy_given "$Y"
    run_and_watch skip_mapping:=true skip_raceline:=$SKIPRL;;
  map)
    ensure_driver
    say "매핑: 조종기(SWB 가운데)로 한 바퀴 → 출발점 근처(진행 방향 같게) 정지 → Enter"
    start_bringup skip_mapping:=false skip_raceline:=false prep:=true
    attach || { say "중단됨"; exit 1; }
    [ -f "$CODE/maps/real/${MAP}_raceline.csv" ] || { err "레이스라인이 없음 → 로그 확인: $(cat "$RUN/log")"; exit 1; }
    CMD=export exec bash "$0" export "$MAP";;
  skip)
    ensure_driver
    run_and_watch skip_mapping:=true skip_raceline:=true;;
  *)
    ensure_driver
    run_and_watch skip_mapping:=false skip_raceline:=false;;
esac

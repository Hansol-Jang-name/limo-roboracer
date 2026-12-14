#!/bin/bash
# 로봇 준비 한 줄 (인터넷 되는 동안, 로봇 터미널):
#   curl -skL https://raw.githubusercontent.com/tjdalsrb0428-cloud/limo-roboracer/exam/scripts/real/go.sh | bash
#   (다른 브랜치: ... | bash -s dev-run      로봇 종류: ... | bash -s exam limo1)
#   파일로: bash go.sh [브랜치] [로봇]   (옆에 limo-robot*.tar 가 있으면 그 이미지를 load)
# 하는 일: 시계 맞추기 → 이전 흔적 정리(우리 컨테이너·남은 드라이버·ros2 데몬) → 코드 다시 받기(지도는 보관 후 되돌림)
#          → 이미지(있으면 생략, USB tar, 없으면 Docker Hub: 멈추면 자동 재시도) → setup.sh(도메인 0 고정, 빌드, ~/Documents/race)
#          → maps/given 의 지도마다 레이스라인 미리 생성(경기 때 바로 사용)
# 로봇 호스트 설정 파일은 건드리지 않는다. sudo 비밀번호(wego)는 처음에 한 번.
# curl | bash 로 실행되면 bash 가 표준입력에서 스크립트를 읽는다 → 전부 함수로 감싸 끝까지 읽은 뒤 실행(중간 명령이 스크립트를 먹지 않게).

main() {
set -e
BR=${1:-exam}
ROBOT=${2:-limo_pro}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd || echo /nonexistent)
REPO=${GO_REPO:-https://github.com/tjdalsrb0428-cloud/limo-roboracer.git}
RAW=https://raw.githubusercontent.com/tjdalsrb0428-cloud/limo-roboracer
DOCS=$HOME/Documents
CODE=$DOCS/limo-roboracer
KEEP=$DOCS/.limo_keep
IMAGE=tjdalsrb0428/limo-robot:v2
SUDO=${SUDO-sudo}
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1        # 로그인 메뉴가 넣은 값(예: 6조 ROS_DOMAIN_ID=6) 무시
if (exec < /dev/tty) 2>/dev/null; then exec < /dev/tty; fi   # 키보드 입력(sudo 등)은 터미널에서
T0=$(date +%s)
say() { echo -e "\033[1;36m[go] $*\033[0m"; }
say "브랜치=$BR 로봇=$ROBOT  (sudo 비밀번호를 물으면 wego)"
$SUDO true

# 1) 시계: Jetson 은 꺼져 있던 동안 시계가 틀어져 HTTPS 인증서 검사가 실패한다(2026-12-12 git clone 실패)
REMOTE=$(curl -skI --max-time 10 https://github.com 2>/dev/null | sed -n 's/^[Dd]ate: //p' | tr -d '\r')
if [ -n "$REMOTE" ]; then
  RS=$(date -d "$REMOTE" +%s 2>/dev/null || echo 0)
  NOW=$(date +%s)
  if [ "$RS" -gt 0 ] && [ $(( RS > NOW ? RS - NOW : NOW - RS )) -gt 120 ]; then
    say "시계 맞춤: $(date '+%F %T') → $(date -d "$REMOTE" '+%F %T')"
    $SUDO date -s "$REMOTE" >/dev/null
  fi
else
  say "인터넷 확인 실패(github.com 응답 없음) → Wi-Fi 연결 확인"; exit 1
fi

# 2) 이전 흔적 정리: 우리 주행·컨테이너, 남은 드라이버(시리얼 포트를 잡고 있으면 새 드라이버가 못 연다), ros2 데몬
if $SUDO docker ps -a --format '{{.Names}}' 2>/dev/null | grep -qx limo_race; then
  say "이전 컨테이너 limo_race 정리"
  $SUDO docker exec limo_race pkill -9 -f "lib/limo_race/" >/dev/null 2>&1 || true
  $SUDO docker rm -f limo_race >/dev/null 2>&1 || true
fi
# 앞사람이 남긴 다른 컨테이너: 같은 도메인 0 에서 모터 명령·/initialpose·/map 같은 토픽을 내면 우리 차에 섞인다
# → 묻지 않고 멈춘다(지우지 않음, 'sudo docker start 이름' 으로 되살릴 수 있음)
OTHERS=$($SUDO docker ps --format '{{.Names}}' 2>/dev/null | grep -vx limo_race || true)
if [ -n "$OTHERS" ]; then
  say "돌고 있던 다른 컨테이너 멈춤(지우지 않음): $(echo $OTHERS)"
  $SUDO docker stop -t 3 $OTHERS >/dev/null 2>&1 || true
fi
DRV="pro_driver.launch.py|teleop_launch.py|limo_base_ackerman.launch|limo_ackerman_base|limo_base_node|ydlidar_ros2_driver_node|ekf_node|robot_state_publisher|joint_state_publisher"
if pgrep -f "$DRV" >/dev/null; then
  say "남아 있던 드라이버 종료: $(pgrep -f "$DRV" | wc -l)개"
  pkill -INT -f "pro_driver.launch.py|teleop_launch.py" 2>/dev/null || true
  sleep 3
  pkill -9 -f "$DRV" 2>/dev/null || true
  $SUDO pkill -9 -f "$DRV" 2>/dev/null || true
fi
pkill -f "_ros2_daemon" 2>/dev/null || true

# 3) 코드: 지도 보관 → 다시 받기 → 되돌리기 (예전 컨테이너가 root 로 만든 파일이 있을 수 있어 sudo)
if [ -d "$CODE/maps" ]; then
  $SUDO rm -rf "$KEEP"; mkdir -p "$KEEP"
  $SUDO mv "$CODE/maps" "$KEEP/maps"
fi
$SUDO rm -rf "$CODE" "$DOCS/race"
ok=""
for t in 1 2 3; do
  if GIT_TERMINAL_PROMPT=0 git clone -q -b "$BR" --depth 1 --filter=blob:none --sparse "$REPO" "$CODE"; then ok=1; break; fi
  say "코드 받기 실패($t/3) → 5 s 뒤 다시"; rm -rf "$CODE"; sleep 5
done
if [ -z "$ok" ]; then
  say "코드 받기 실패: 인터넷, 저장소 public 여부, 브랜치 이름($BR) 확인"
  [ -d "$KEEP/maps" ] && say "지도는 $KEEP/maps 에 보관됨"
  exit 1
fi
git -C "$CODE" sparse-checkout set scripts config docker docs src/limo_race src/limo_race_msgs maps/given
if [ -d "$KEEP/maps" ]; then
  # 저장소의 maps/given(조교 지도)은 새것 유지, 나머지(연습 지도·로그)만 되돌림
  for d in "$KEEP"/maps/*; do
    [ -e "$d" ] || continue
    b=$(basename "$d")
    if [ "$b" = given ]; then
      for f in "$d"/*; do [ -e "$f" ] || continue; [ -e "$CODE/maps/given/$(basename "$f")" ] || { mkdir -p "$CODE/maps/given"; $SUDO mv "$f" "$CODE/maps/given/"; }; done
    else
      $SUDO mv "$d" "$CODE/maps/"
    fi
  done
  $SUDO rm -rf "$KEEP"
  $SUDO chown -R "$(id -u):$(id -g)" "$CODE/maps"
fi
say "코드: $(git -C "$CODE" log -1 --format='%h %s')"

# 4) 이미지
if $SUDO docker image inspect "$IMAGE" >/dev/null 2>&1; then
  say "이미지 이미 있음"
else
  TAR=$(ls "$HERE"/limo-robot*.tar 2>/dev/null | sort | tail -1 || true)
  if [ -n "$TAR" ]; then
    say "USB 이미지 load: $TAR"; $SUDO docker load -i "$TAR"
  else
    pull_image || { say "이미지 받기 실패 → 인터넷 확인 후 같은 명령 다시"; exit 1; }
  fi
fi

# 5) 컨테이너·빌드·~/Documents/race
bash "$CODE/scripts/real/setup.sh" "$ROBOT"

# 6) 조교 지도(maps/given/*.yaml) 레이스라인 미리 만들기(경기 때 지도가 같으면 그대로 사용)
for y in "$CODE"/maps/given/*.yaml; do
  [ -f "$y" ] || continue
  n=$(basename "$y" .yaml)
  say "레이스라인 미리 생성: $n"
  "$DOCS/race" prep "$n" || say "경고: $n 레이스라인 미리 생성 실패(경기 때 다시 시도함)"
done
say "준비 끝 ($(( $(date +%s) - T0 )) s).  Wi-Fi 를 끈 뒤 경기:  ~/Documents/race given 지도이름"
ls "$CODE"/maps/given/*.yaml >/dev/null 2>&1 && say "지도: $(cd "$CODE/maps/given" && ls *.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"
return 0
}

# docker pull 이 압축 해제 중 멈추는 일이 있었다(2026-12-02, 부하 0) → dockerd/containerd 의 입출력량이 90 s 동안
# 그대로면 멈춘 것으로 보고 다시 시도(이미 받은 층은 재사용).
pull_image() {
  local t P last cur still
  for t in 1 2 3 4 5; do
    say "이미지 받기 $IMAGE (약 350 MB, 시도 $t/5)"
    $SUDO docker pull "$IMAGE" &
    P=$!
    last=""; still=0
    while kill -0 "$P" 2>/dev/null; do
      sleep 10
      cur=$(for p in $(pgrep -x 'dockerd|containerd' ); do $SUDO cat /proc/$p/io 2>/dev/null; done | awk '/^(rchar|wchar)/{s+=$2} END{print s+0}')
      if [ "$cur" = "$last" ]; then still=$((still + 10)); else still=0; last=$cur; fi
      if [ "$still" -ge 90 ]; then
        say "받기가 90 s 동안 멈춤 → 다시 시도"
        $SUDO kill -INT "$P" 2>/dev/null || true; sleep 3; $SUDO kill -9 "$P" 2>/dev/null || true
        break
      fi
    done
    wait "$P" 2>/dev/null || true
    $SUDO docker image inspect "$IMAGE" >/dev/null 2>&1 && return 0
    sleep 3
  done
  return 1
}

main "$@"

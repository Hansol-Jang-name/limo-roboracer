#!/bin/bash
# USB 한 줄 셋업: USB 에 이 파일과 이미지 tar 를 같이 두고, 로봇 터미널에서
#   bash /media/wego/MINGYU/go.sh            # dev 브랜치, limo_pro
#   bash /media/wego/MINGYU/go.sh dev-run    # 다른 브랜치로 바꾸기(지도는 유지)
#   bash /media/wego/MINGYU/go.sh dev limo1  # 로봇 종류 지정
# 하는 일: 이전 주행 끄기 → 지도 보관 → 코드 다시 받기(GitHub) → 지도 되돌리기
#          → 이미지 load(USB, 이미 있으면 생략. tar 가 없으면 Docker Hub) → setup.sh
set -e
BR=${1:-dev}
ROBOT=${2:-limo_pro}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=${GO_REPO:-https://github.com/tjdalsrb0428-cloud/limo-roboracer.git}
DOCS=$HOME/Documents
CODE=$DOCS/limo-roboracer
KEEP=$DOCS/.limo_keep
IMAGE=tjdalsrb0428/limo-robot:v2
T0=$(date +%s)
echo "[go] 브랜치=$BR 로봇=$ROBOT  (sudo 비번을 물으면 wego)"
sudo true

# 1) 이전 주행·드라이버 끄기
[ -x "$DOCS/race" ] && { "$DOCS/race" off || true; }

# 2) 지도·로그 보관 → 코드 다시 받기 → 되돌리기
mkdir -p "$KEEP"                                   # 지난번 실패로 남은 보관본이 있으면 그대로 쓴다
for d in maps .run; do
  [ -d "$CODE/$d" ] && { rm -rf "$KEEP/$d"; mv "$CODE/$d" "$KEEP/"; }
done
rm -rf "$CODE"
if ! GIT_TERMINAL_PROMPT=0 git clone -q -b "$BR" --depth 1 --filter=blob:none --sparse "$REPO" "$CODE"; then
  echo "[go] 코드 받기 실패: 인터넷 연결, GitHub 저장소 public 여부, 브랜치 이름($BR) 확인"
  [ -d "$KEEP/maps" ] && echo "[go] 지도는 $KEEP/maps 에 보관됨"
  exit 1
fi
git -C "$CODE" sparse-checkout set scripts config docker docs src/limo_race src/limo_race_msgs
[ -d "$KEEP/maps" ] && mv "$KEEP/maps" "$CODE/"
[ -d "$KEEP/.run" ] && mv "$KEEP/.run" "$CODE/"
rmdir "$KEEP" 2>/dev/null || true
echo "[go] 코드: $(git -C "$CODE" log -1 --format='%h %s')"

# 3) 이미지: 이미 있으면 생략, 없으면 USB tar, 그것도 없으면 Docker Hub
ARGS=()
TAR=$(ls "$HERE"/limo-robot*.tar 2>/dev/null | sort | tail -1 || true)
if sudo docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "[go] 이미지 이미 있음 → load 생략"
elif [ -n "$TAR" ]; then
  ARGS=(--tar "$TAR")
else
  echo "[go] USB 에 이미지 tar 없음 → Docker Hub 에서 받음"
fi

# 4) 컨테이너·빌드·~/Documents/race 생성
bash "$CODE/scripts/real/setup.sh" "$ROBOT" "${ARGS[@]}"
echo "[go] 셋업 시간 $(( $(date +%s) - T0 )) s"

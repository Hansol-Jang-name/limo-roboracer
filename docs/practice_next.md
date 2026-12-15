# 다음 실습 절차서 (2시간, LIMO Pro · 2026-12-07 갱신)

목표: **① dev 검증(명령 한 줄 + 장애물 반응 개선) → ② dev-run 검증(조향 자동 보정 + 레이스라인 보완 + 위치 경고)**.
원칙: 로봇 호스트 파일은 수정하지 않는다(우리 것은 `~/Documents` 안에만). 주행·기록 중 대용량 작업(docker pull, 큰 복사) 금지.
비상 정지는 언제나 **조종기 SWB 가운데**.

| 시간 | 단계 |
|---|---|
| 0~15분 | 1. 하드웨어 · 2. 핫스팟·SSH |
| 15~40분 | 3. 코드·셋업 (**pull 또는 USB load 시간 재기**) |
| 40~75분 | 4. dev 시험 |
| 75~105분 | 5. dev-run 시험 |
| 105~120분 | 6. 저장 · 7. 정리 |

---

## 0. 전날 준비 (노트북)
- [ ] GitHub에 dev·dev-run 최신이 올라갔는지: `git log origin/dev -1 --oneline; git log origin/dev-run -1 --oneline`
- [ ] USB 메모리에 이미지: `cp /home/mksung0428/limo-robot_v2.tar /media/mksung0428/USB이름/` (347 MB)
- [ ] 줄자, 노트북 충전기, USB Wi-Fi 동글, 폰 충전(핫스팟), 상자 2~3개(장애물), 가는 다리 물건(의자 등은 현장)

## 1. 하드웨어 (5분)
- [ ] 바닥에 놓기, 로봇 번호 기록: ______ (시험 때 다른 Pro 를 받아도 되게 만드는 중 → 번호별 결과 비교용)
- [ ] 바퀴 노브 = Ackermann, 전원 버튼 **살살 길게**, 앞 LED 녹색
- [ ] 조종기 SWB **가운데**(수동)로 전후진·조향 살짝 확인

## 2. 핫스팟·SSH (10분) — 학교 Wi-Fi는 로봇이 자주 끊김 → **핫스팟부터**
로봇 화면에서 핫스팟 연결 → 로봇 터미널 `hostname -I` → IP 기록: ______. 노트북(같은 핫스팟):
```bash
ssh -o ServerAliveInterval=5 wego@172.20.10.로봇IP
```
비번 `wego`, 메뉴 `1`. 창은 **하나면 된다**(필요하면 같은 방법으로 하나 더).

## 3. 코드·셋업 — 시간을 잰다 (GitHub 저장소 public 확인)
USB(`MINGYU`, 이미지 tar + go.sh)를 로봇에 꽂고:
```bash
bash /media/wego/MINGYU/go.sh
```
- go.sh = 이전 주행 끄기 → 코드 받기(dev) → USB 이미지 load(이미 있으면 생략) → 컨테이너·빌드. 끝에 `[go] 셋업 시간 __ s` 기록.
- sudo 비번 `wego`. `코드 받기 실패`면 인터넷·저장소 public 확인.
- USB 가 없을 때(Docker Hub pull):
```bash
rm -rf ~/Documents/limo-roboracer
git clone -b dev --depth 1 --filter=blob:none --sparse https://github.com/tjdalsrb0428-cloud/limo-roboracer.git ~/Documents/limo-roboracer
cd ~/Documents/limo-roboracer && git sparse-checkout set scripts config docker docs src/limo_race src/limo_race_msgs
time bash scripts/real/setup.sh limo_pro
```
- 끝에 `준비 끝. 주행: ~/Documents/race` 가 나오면 성공. USB 는 빼도 된다.

## 4. dev 시험 (35분)
### 4-1. Q1 흐름 (매핑부터)
조종기 SWB **가운데**(수동):
```bash
~/Documents/race
```
1. 드라이버 자동 시작 → `센서 OK` → 매핑 시작.
2. 조종기로 한 바퀴(0.3~0.5 m/s) → **섬 옆 직선 구간 가운데**에서 출발과 같은 방향으로 세움 → **Enter**.
   - `루프 보정 없이 저장됨`이면: 출발점 근처로 가서 Enter(다시 저장), 그래도 안 되면 `y` Enter(그 지도로 진행).
3. 레이스라인 자동 생성(`레이스라인: 길이 __ m, 최대곡률 __, 최소벽거리 __` 기록) → 주행 준비.
4. `READY` → SWB **위**(코드 제어) → **Enter** = 출발.
5. 정지: **Ctrl+C** (몇 초 안에 `정지 완료`). 위험하면 SWB 가운데 먼저.

### 4-2. 반복 주행 (매핑 생략)
```bash
~/Documents/race skip 0.5      # 0.5 m/s
~/Documents/race skip          # 1.0 m/s (기본)
~/Documents/race skip lite:=false   # 계산 줄이기 끔(비교용)
```
| # | 시험 | 명령 | 기록 |
|---|---|---|---|
| 4-a | 정지 상태 자기 몸체 점 | READY 후 출발 전, 다른 창 컨테이너에서 `timeout 5 ros2 topic echo /race/plan --field n_obstacle` | 0 근처(주변 1~2 m 비우고) |
| 4-b | 1.0 m/s 3바퀴 | `race skip` | LAP, plan ms, obs, o, 벽 접촉 |
| 4-c | lite 끔 | `race skip lite:=false` | 4-b 와 비교 |
| 4-d | 장애물 | 박스 1~2개 + 가는 다리 | 충돌, 피하기 시작한 거리(영상) |
| 4-e | 사람 끼어들기 | 주행 중 2 m 앞 | 반응 시간(영상) |
| 4-f | 후진 탈출 | `race skip 0.3` + 통로 막기 | `정지 감지`, `Hybrid A*`, 실제 후진 |
| 4-g | SSH 끊김 | 주행 중 노트북 Wi-Fi 끄기 → 다시 켜고 ssh → `~/Documents/race` | 주행 계속됐는지, 다시 연결되는지, Ctrl+C 정지 |
- 컨테이너 창이 필요하면: `sudo docker exec -it limo_race bash`
- 로그는 자동 저장(`maps/real/logs/`) → 화면 복사 안 해도 됨. 영상은 시험 번호를 말하고 찍기.

## 5. dev-run 시험 (30분)
### 5-1. 바꾸기 (2분, 지도는 그대로 남는다)
```bash
bash /media/wego/MINGYU/go.sh dev-run        # USB 없으면: ~/Documents/race off 후 아래 두 줄
# cd ~/Documents/limo-roboracer && git fetch --depth 1 origin dev-run && git checkout -B dev-run FETCH_HEAD
# bash scripts/real/setup.sh limo_pro
```
### 5-2. 시험
| # | 시험 | 명령 | 기록 |
|---|---|---|---|
| 5-a | 레이스라인 다시 만들기 | `~/Documents/race skip skip_raceline:=false` | 길이·곡률을 4-1 과 비교(곡률 1.25 근처면 좋음) |
| 5-b | 조향 자동 보정 1.0 m/s 3바퀴 | `~/Documents/race skip` | `[조향 자동보정] 배율 __, 0점 __` (5 s 마다), LAP, o — 4-b 와 비교 |
| 5-c | 자동 보정 켬(기본 끔) | `~/Documents/race skip learn:=true` | 5-b 와 비교 |
| 5-d | 위치 경고 | 주행 중 정지(Ctrl+C) → 차를 손으로 1 m 옮김 → `race skip` → Enter | `위치 불확실` 경고가 뜨는지 → Ctrl+C → 출발 위치에 놓고 `race skip` → READY 에서 `r` Enter → 출발 |
| 5-e | 새 매핑 | `~/Documents/race t2` (지도 이름 t2) | 매핑 끝을 일부러 섬 끝 옆에서 → 레이스라인이 실패 없이 나오는지 |
- 5-b 의 배율이 0.6~0.9, 0점이 ±0.03 안이면 정상(11-18 측정: 배율 0.725, 0점 −0.0065).

## 6. 결과 저장 (5분) — 지도·로그·드라이버 로그 전부
```bash
ls /media/wego/
cp -r ~/Documents/limo-roboracer/maps/real ~/Documents/limo-roboracer/.run /media/wego/USB이름/
```

## 7. 정리 (10분) — 반드시
```bash
bash ~/Documents/limo-roboracer/scripts/real/teardown.sh      # 주행·드라이버 종료 → 컨테이너·이미지·코드·~/Documents/race 삭제 (y)
sudo nmcli con show        # 오늘 새로 저장한 Wi-Fi 가 있으면: sudo nmcli con delete 이름
sudo shutdown now
```

---

## 문제 대처
| 증상 | 원인·대처 |
|---|---|
| `컨테이너 limo_race 없음` | 3단계 setup.sh 먼저 |
| `센서가 안 들어옴` | 드라이버 로그가 나옴 → `~/Documents/race off` 후 다시. 라이다 `Failed`면 USB 케이블·전원 확인 |
| "Invalid motion mode" 계속 | 조교 launch 의 범용 드라이버가 따로 떠 있음 → 그 창 Ctrl+C, `~/Documents/race off` 후 다시 |
| SSH 가 끊김 | 차는 계속 달림 → SWB 가운데, 다시 ssh 후 `~/Documents/race` → 이어 붙음 → Ctrl+C |
| READY 안 뜸 | 로그에서 localizer 점수 확인, 드라이버 켜져 있는지(`pgrep -af limo_ackerman_base`) |
| 차가 이상한 방향 / 손으로 옮김 / `위치 불확실` | Ctrl+C → 출발 위치·방향에 놓기 → `~/Documents/race skip` (READY 에서 `r` Enter 해도 됨) |
| 로봇이 명령에 안 움직임 | SWB 위인지, 배터리 |
| 레이스라인 생성 실패 | 지도는 저장돼 있음 → `~/Documents/race t1` 로 다시 매핑(끝을 섬 옆 직선 가운데) |
| docker pull 멈춤 | Ctrl+C 후 setup.sh 다시, 또 멈추면 `--tar USB` |
| v2 이미지에서 모듈 없음 | `bash scripts/real/setup.sh limo_pro --image tjdalsrb0428/limo-robot:v1` |
| 성공 버전으로 돌아가기 | `~/Documents/race off` → 3단계 clone 에서 `-b dev` 빼고(main) → setup.sh. main 은 run.sh 없음 → 예전 단계별 명령(docs/ros2_commands.md) |

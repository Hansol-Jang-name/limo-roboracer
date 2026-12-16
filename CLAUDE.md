## 응답 규칙
- 반말체(~이다), 간결하게, 필요한 말만. 코드/명령은 복붙 가능하게.(사용자가 직접 해야 할 경우가 생긴다면)

# LIMO 자율주행 레이싱 (완성: 2026-10-03)

Gazebo 시뮬레이션의 Ackermann 조향 LIMO로 **처음 보는 트랙을 현장 매핑 → 최단·최고속 경로 자동 생성 → 장애물 회피하며 무한 랩 주행**하는 시스템.
Nav2/AMCL/cartographer 없이 `scripts/race/`의 자체 구현으로 동작한다. 사용자가 여러 번 직접 검증하고 완성을 선언했다.

## 1. 환경
- Ubuntu 22.04 호스트 + Docker 컨테이너 `limo_gazebo_humble`(ROS2 Humble, Gazebo Classic 11). docker.sh 재실행 금지.
- 워크스페이스(호스트=컨테이너 동일 경로): `/home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble` → 항상 절대경로, `~` 금지.
  컨테이너는 이 워크스페이스만 마운트한다(USB `/media`, `~/Downloads` 다른 폴더는 컨테이너에서 안 보임 → 호스트에서 ws로 복사).
- 호스트에도 ROS가 있고 `~/ros2_ws`를 source 한다 → `ros2`, `python3 scripts/race/...`는 반드시 컨테이너(`root@` 프롬프트) 안에서.
- 컨테이너 접속: 첫 터미널 `docker start -ai limo_gazebo_humble`(꺼져 있으면 켜고 접속, 여기서 exit 하면 컨테이너 종료), 나머지 `docker exec -it limo_gazebo_humble bash`.
  (alias `limo-enter`, `gazebo`, `mapping`, `teleop` 등은 남아 있지만 시험에서는 alias 금지)
- 로봇 limo_ackermann: 제자리회전 불가, 휠베이스 0.24 m, 최대 조향 0.42 rad(최소 회전반경 약 0.56 m), 차체(바퀴 포함) 약 0.33×0.26 m, 최대속도 1.0 m/s.
- GitHub: tjdalsrb0428-cloud/limo-roboracer (private, main). 의미 있는 변경마다 구체적 메시지로 커밋.
- 노트북: LG gram 16Z90TP. 내장 Wi-Fi(Intel BE201, 8086:7740)는 커널 6.8용 펌웨어가 없어 미작동 → USB 동글(RTL8192EU) 사용. 해결은 커널 6.11+ 필요(시험 전에는 건드리지 않음).

## 2. 시험 규정 (중간고사 최종 공지, 2026-10-14)
- 순서: **Q1 준비 7분 → Q1 주행 3분 → Q2 준비 5분 → Q2 주행 5분**. 준비 초과 시 실패. 본인 시작 5분 전 도착해 노트북 부팅 등 준비 완료.
- **맵(트랙)은 바뀌지 않지만 기존 매핑 파일은 전부 지우고 매핑부터 다시** → 시험 전 `maps/exam/` 비우기(root 소유라 컨테이너에서
  `rm -rf maps/exam/*`; odom_mapper가 폴더 없으면 자동 생성). 저장 지도(q1 등) 사용 불가.
- Q1: 장애물 없는 맵에서 매핑 → global path 생성 → 주행.
- Q2: USB의 obstacle map .world 3개 중 학생이 각 그룹 시작 시 직접 골라 배포. **Q1 맵과 똑같고 장애물만 추가 → 추가 매핑 X, Q1 global path 그대로 사용**,
  local planner(라이다 실시간 장애물 인식)로 회피 주행.
- **Q2 랩타임 = 한 바퀴 완주 시간.** 학생이 "시작"을 외치는 순간부터 완주까지. 본인 폰 촬영으로 시간 측정 허용(화면 녹화는 리소스 때문에 비추천).
- 인터넷 연결 금지, 메모장·노션·단축키 금지, 모든 명령 직접 타이핑. **Tab 자동완성 가능, 윗 방향키(이전 명령) 금지.** 시험 중 질의응답 금지.
- 알고리즘 자유(오픈소스/Claude 허용). alias 금지.
- 시험은 본인 노트북. "컨테이너에 있던 것 다 지운다"는 최종 공지 기준 = 기존 매핑 파일 삭제로 해석(컨테이너 재생성 언급 없음).
  컨테이너는 조교 이미지 `yspark98/limo:gazebo_humble` 기반이고, 원본 이미지에는 scikit-image 없음(raceline.py 필요), numpy 1.21/scipy 1.8, pip 없음.
  지금 컨테이너에 추가 설치돼 있음(numpy 1.26, scipy 1.15, skimage 0.25). 컨테이너를 원본으로 재생성해야 하면 그 전에 `docker commit`으로 이미지 저장 필요.
  ws(호스트 마운트)는 컨테이너 삭제와 무관.
- "시작"과 동시에 랩타임 측정(심사위원 스톱워치, Gazebo 화면 보면서). 무한 랩으로 돌리다 학생이 Ctrl+C로 정지.
  출발선/완주 인지·자동정지 로직은 넣지 않음(심사위원마다 측정 방식이 다름).

## 3. 실행 방법 (단계별, 터미널 A~D)
| 터미널 | 용도 | 위치 |
|---|---|---|
| A | Gazebo + RViz (켜두기) | 컨테이너 |
| B | 매핑 → 레이스라인 → 드라이버 | 컨테이너 |
| C | 출발 명령 go.py | 컨테이너 |
| D | USB → ws 복사 | 호스트 |

```bash
# ===== Q1: 장애물 없는 맵 (매핑 + 주행) =====
# D (호스트): USB world 복사 (Q1, Q2 같이)
ls /media/mksung0428/ ; ls /media/mksung0428/USB이름/
cp /media/mksung0428/USB이름/Q1파일.world /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble/
cp /media/mksung0428/USB이름/Q2파일.world /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble/
# A
xhost +local:docker
docker start -ai limo_gazebo_humble
cd /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble
ros2 launch limo_car roboracer_sim.launch.py world:=$PWD/Q1파일.world   # 기본 트랙이면 world:= 생략
# B
docker exec -it limo_gazebo_humble bash
cd /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble
python3 scripts/race/odom_mapper.py maps/exam/q          # 키보드로 한 바퀴 → Gazebo Ctrl+R(출발선 복귀) → 터미널 B에서 Ctrl+C(정지+저장)
python3 scripts/race/raceline.py maps/exam/q.yaml        # global path 생성
python3 scripts/race/race_driver.py --map maps/exam/q.yaml   # READY 대기(RViz에 지도+파란 선)
# C
docker exec -it limo_gazebo_humble bash
cd /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble
python3 scripts/race/go.py                 # "시작"과 동시에 엔터 → 약 0.1초 안에 출발
# 정지: B Ctrl+C(속도 0 발행 후 종료) → A Ctrl+C. 남으면: pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f rviz2

# ===== Q2: 장애물 있는 맵 (매핑 없음, Q1 지도 사용) =====
# A
ros2 launch limo_car roboracer_sim.launch.py world:=$PWD/Q2파일.world
# B  (odom_mapper·raceline 치지 않음)
python3 scripts/race/race_driver.py --map maps/exam/q.yaml
# C
python3 scripts/race/go.py
```
- 매핑은 반드시 장애물 없는 world에서. 장애물 world에서 매핑하면 장애물이 지도에 벽으로 찍힘(2026-10-14 `ifac1` 지도가 이 상태였음 → RViz에 장애물 표시).
- Q2 RViz: 회색 지도엔 장애물 없음이 정상. 파란 선(global)은 장애물을 관통, 초록 선(local)이 비켜 감.
- `race_driver.py --global-only`: local planner(lattice·장애물 인식·Hybrid A*) 끄고 레이스라인만 pure pursuit 추종, 초록 선 없음.
  "Q1에서는 local 켜지 마라"는 말 대비(2026-10-20). 장애물 회피 없음 → Q1 전용. 기본 트랙 GT 지도 3바퀴 42.2~42.4 s 무충돌. 안 붙이면 기존 동작 그대로.
- 드라이버는 `--map X.yaml`이면 `X_raceline.csv`(global path), `X_traj.csv`를 자동 로드(`--line`으로 지정 가능).
- 지도 이름 지정: `odom_mapper.py maps/exam/이름` → `raceline.py maps/exam/이름.yaml` → `race_driver.py --map maps/exam/이름.yaml`.
  이름 생략 시 `maps/exam/map.*`(매번 덮어씀). 저장된 지도로 시작하면 매핑 생략 가능(테스트용, 시험에서는 저장 지도 사용 불가).
- 저장해 둔 지도: `maps/exam/q1.yaml`(기본 트랙), `maps/exam/obs6.yaml`(obs6). `maps/exam/`는 gitignore, 컨테이너(root) 소유.
- 통합 실행(유지): `python3 scripts/race/exam.py [--world W.world]` → Gazebo~드라이버를 한 터미널에서, 매핑 끝·출발 모두 엔터(드라이버에 `--enter`).
  사용자 요청으로 통합본은 남겨두되 주로 단계별 실행을 쓴다.
- 준비 시간: Q1 Gazebo 기동~READY 약 90~140초(매핑 한 바퀴가 대부분, 제한 7분), Q2 1분 이내(제한 5분).
- 키보드(매퍼): i 전진, u/o 좌/우 전진, , 후진(m/. 좌/우 후진), k 정지, q/z 속도 ±(기본 0.5, 최대 0.8), w/x 조향 ±.

## 4. 파일 구조 (scripts/race)
| 파일 | 역할 |
|---|---|
| `odom_mapper.py` | odom 기반 점유격자 매핑 + 내장 키보드 조종, Ctrl+C 시 `.pgm/.yaml/_traj.csv` 저장 |
| `raceline.py` | 지도+출발 pose → 레이스라인(global path) `_raceline.csv/.png`. ROS 불필요 |
| `race_driver.py` | 주행 노드: 장애물 인식 + Frenet lattice local planner + pure pursuit, 지도/경로 RViz 발행 |
| `go.py` | /race/go(std_msgs/Empty) 발행 → 드라이버 출발 |
| `hybrid_astar.py` | 막힘 탈출용 Hybrid A*(전진/후진) + 옵션 전역 탐색 |
| `exam.py` | 통합 실행기(Gazebo→매핑→레이스라인→드라이버) |
| `make_obs_world.py` | 테스트용 0.65 m 박스 world 생성 |
| `record_traj.py` | (`exam.py --carto` 전용) cartographer 매핑 궤적 기록 |

수정한 패키지 파일:
- `src/limo_ros2/limo_car/gazebo/ackermann.xacro`: ackermann 플러그인 max_speed 0.5→1.0, 차체 충돌박스는 수업 배포본(2026-10-07) 값 0.19×0.31 사용(예전엔 0.31×0.19로 고쳐 썼음, 배포본으로도 ifac_roboracer_obstacles_1 무충돌)
- `ackermann_twist_adapter.py`: max_speed 1.0 (Twist 회전속도 → 조향각 변환)
- `launch/roboracer_sim.launch.py`: `gui` 인자, `ROS_LOCALHOST_ONLY=1`, `GAZEBO_IP=127.0.0.1` 설정(오프라인/학교망 혼선 대비). 스폰 (0, 1, yaw 0) = 출발선
- `rviz/gazebo.rviz`: Map, LaserScan, Raceline(/race/raceline 파랑), Local Path(/race/local_path 초록), Car Pose(/odom 주황 화살표)
- `scripts/ackermann_teleop.py`: ROS_LOCALHOST_ONLY=1
- 테스트 world: `src/limo_ros2/limo_car/worlds/test/obs1~6.world` (obs4 = 0.35 m 강제 게이트 2곳, obs5 = 박스-벽 0.35 m, obs6 = 가운데3/양옆3+3 혼합 9개)

## 5. 데이터 흐름
```
Gazebo ─/scan, /odom, TF(odom→base_link)─▶ odom_mapper ─▶ map.pgm/.yaml + map_traj.csv ─▶ raceline ─▶ map_raceline.csv
Gazebo ─/scan, /odom, TF─▶ race_driver ─/cmd_vel─▶ ackermann_twist_adapter ─▶ LIMO
go.py ─/race/go─▶ race_driver ─/map, /race/raceline, /race/local_path, TF(map→odom 항등)─▶ RViz
```
모든 스크립트와 런치는 `ROS_LOCALHOST_ONLY=1`을 **강제** 설정한다(컨테이너 대화형 셸 기본값이 0이라 setdefault로는 노드끼리 어긋났던 문제).

## 6. 알고리즘 상세

### 6-1. 매핑 (odom_mapper.py) — odom 기반 점유격자, log-odds
- 위치: Gazebo ackermann 플러그인 /odom = 시뮬레이터의 실제 위치(오차 0). → 위치를 아는 매핑(mapping with known poses), SLAM 불필요.
- 격자 0.025 m, 크기 60×60 m(첫 스캔 위치 중심 ±30 m; 36×24 m였을 때 큰 리허설 트랙에서 지도가 잘려 레이스라인 실패 → 확대).
- 각 레이: 지나간 칸 log-odds −0.4, 끝점 칸 +0.9(같은 스캔에서 깎인 몫 보상), 범위 [−2.0, 3.5]. 반사 없는 레이는 5 m까지 빈칸.
- 판정: p<0.35 빈칸(254), p>0.65 벽(0), 나머지 미관측(205). 저장은 관측 영역+10칸만 잘라 `.pgm` + `.yaml`(trinary, resolution, origin).
- 궤적 `_traj.csv`(x,y,yaw) 기록, 마지막 줄 = 종료 시점 /odom = **출발 pose**.
- Gazebo 리셋(Ctrl+R) 대비: 스캔 5개(약 0.5 s) 지연 반영. 시뮬 시간 역행(>0.2 s) 또는 위치 순간이동(>0.3 m) 감지 시 대기 스캔 폐기 + TF 버퍼 초기화 + 1 s 무시(유령 벽 방지).
- /map은 1 Hz, 그린 영역만 잘라 발행. map→odom 항등 static TF 발행. 터미널(tty)이면 키보드 조종(10 Hz /cmd_vel), Ctrl+C = 정지 5회 + 저장.

### 6-2. 위치추정 (Localization)
- 별도 알고리즘 없음. map 프레임 = odom 프레임(항등 static TF), odom = 실제 위치를 그대로 사용. 드라이버는 TF `odom→base_link`로 자세를 읽는다.
- RViz에서 라이다 점이 지도 벽과 겹치는 것은 위치가 정답이기 때문(추정 결과 아님).
- AMCL(cartographer 지도 + 파티클 필터)은 비교 후 미채택: 고속/긴 직선에서 위치가 튀어 0.35 m 틈에서 충돌, cartographer는 긴 직선에서 지도 늘어짐.
  `exam.py --carto`로 예전 방식 사용 가능(최근 미검증). 실제 로봇이면 휠 오도메트리 오차 때문에 위치추정이 필요하다.

### 6-3. Global path (raceline.py)
목표: 벽 여유 0.30 m를 지키며 차가 돌 수 있는(곡률 ≤ 1.25, 반경 0.8 m) 가장 짧은 한 바퀴.
1. **지도 정리(GridMap)**: 점유 칸을 1칸 팽창 후 8-연결 라벨링, 바운딩박스 대각선 1.4 m 미만인 독립 덩어리 = 박스 장애물(blobs)로 분리.
   빈칸 = 흰색만(occ_p<0.1), closing 2회로 작은 미관측 구멍 메움, 경계 대부분이 빈칸인 미관측 섬은 빈칸, 매핑 궤적 주변 0.6 m(밝은 칸) 빈칸 확정.
   궤적에서 0.3 m 이상 순간이동한 구간(리셋)은 잇지 않음(벽을 가로지르는 띠 방지). 거리변환으로 벽까지 거리 `dist`.
2. **루프 추출(extract_loop)**: 출발 pose에서 진행방향 수직선으로 트랙을 자르고(통과 불가 처리), 비용 1 + 0.5/max(dist, 0.05)(dist ≥ c_min만 통과)로
   출발점 앞 seed → 뒤 seed 최소비용 경로(skimage MCP_Geometric). c_min 0.25 → 0.20 → 0.16 → 0.13 순으로 시도.
3. **deseam**: 추출 루프가 출발점을 강제로 지나 생기는 S자 꺾임 제거 — 출발점 앞뒤 1.2 m를 지우고 주기 스플라인으로 재연결(여유 위반 시 원본).
4. **taut(elastic band)**: 가우시안 평활 후 0.4 → 0.2 → 0.1 m 간격으로, 라플라시안(0.3) 당김 + 벽 0.30 m 이내 점을 기울기 방향으로 최대 0.04 m 밀어냄 반복 → 최단선.
5. **곡률 제한 QP(optimize/solve_offsets)**: 기준선 r_i, 법선 n_i, p_i = r_i + a_i n_i, lb ≤ a ≤ ub(벽 여유 0.30 m 구간).
   min Σ|p_{i+1}−p_i|² + Σ w_i|p_{i+1}−2p_i+p_{i−1}|², L-BFGS-B. w_i 초기 (0.3/ds)², 곡률 > 1.25×0.92 구간 주변 0.6 m의 w_i ×1.8 반복(최대 25회).
   곡률 ≤ 1.7(K_ACCEPT) & 여유 OK면 채택. QP 결과 여유 < 0.12(0.35 m 틈 등)면 추출 루프를 가우시안(σ 4→2→1) 평활한 중앙 루프 사용.
   (옵션 `--astar`: 곡률 미달 시 전역 Hybrid A* 기준선 — 기본 비활성)
6. **장애물 회피 DP(avoid_dp, 박스가 있을 때)**: 0.3 m 정거장 × 오프셋 −1.6~+1.6 m(0.04 m).
   벽 거리 = 지도 dist − 0.03(STATIC_BIAS), 박스 거리 = blobs 거리변환. 차체 원 5개로 에지(4개 보간점) 검사.
   에지 비용 = (0.6 + 80·f_t)·Δo²/ds + 0.6·ds·o² + ds·[40·max(0, 0.30−벽)² + 150·max(0, 0.45−박스)²], f_t = clip((0.25−여유)/0.08, 0, 1)(좁은 곳 횡이동 억제), |Δo| ≤ 0.21 m.
   **2차 DP**: 상태 (직전 오프셋, 현재 오프셋), 곡률 ≈ k_ref/(1 − k_ref·o) + o″(o″ = 2차 차분/ds²)가 한도 초과면 금지, 곡률 벌점 0.05·ds·o″².
   기준 단계: (c_hard 0.165, 곡률 1.5) → (0.142, 1.5) → (0.165, 1.75) → (0.142, 1.75) → (0.12, 1.75) → (0.12, 무제한).
   고정점(오프셋 0)은 박스에서 가장 먼 정거장(출발선 근처에 두면 게이트 앞 S자 꺾임 발생). 결과는 σ=1 정거장 평활(충돌 구간 제외) 후 0.1 m 리샘플.
7. 출발 pose에 가장 가까운 점이 0번이 되게 회전해 저장. 인자 생략 시 `maps/exam/map.yaml`, 궤적 자동, 출발 pose = 궤적 마지막 줄.

### 6-4. 장애물 인식 (race_driver.py on_scan)
- 라이다 점을 맵 좌표로 변환(스캔 시점의 정확한 TF만 사용, 없으면 버림 — 오래된 자세로 변환하면 장애물이 번짐). 0.12 m < r < 5.5 m.
- 지도 벽에서 0.22 m(WALL_TOL) 이상 떨어진 점 = 장애물. 0.15 m 내 이웃 2개 미만(자기 포함 3개 미만) 외톨이 점 = 잡음 제거.
- 최근 3 s(OBS_MEM) 누적. 그림자 확장은 비활성(비스듬한 면 그림자가 틈을 막음).
- 장애물 거리: 로컬 ±6 m 창의 2.5 cm 거리변환 + 0.3 m 이내는 KD-tree(1 cm 중복 제거)로 실제 점까지 정밀 거리. 로그 `obs=N` = 장애물 점 수.
- 지도 박스 셀을 장애물 점으로 넣는 것은 비활성(USE_BLOB_PTS=False, 래스터 오차로 틈 좁아짐) → 박스 회피는 라이다로.

### 6-5. Local planner (race_driver.py lattice/plan_step, 10 Hz)
- Frenet: 레이스라인(주기 3차 스플라인, 0.05 m) 기준 s(진행), d(횡편차).
- 정거장 0.4 m × 18개(7.2 m), 횡후보 −1.6~+1.6 m(0.08 m, 41개) + 정거장별 "여유 능선" 노드 최대 6개(0.01 m 해상도 여유 극대점 = 좁은 틈 중앙).
- 차체: 원 5개(오프셋 −0.12, −0.06, 0, 0.06, 0.12 m, 반지름 0.1325 m). 원 중심 최소 거리 C_HARD 0.165 m(겉면 여유 약 3 cm).
  정적맵 거리 = 지도 dist − 0.03. 첫 구간 앞부분은 C_START 0.12까지 완화(이미 붙어 있어도 빠져나오는 경로 허용).
- 비용 = 0.6·d² + (3 + 80·f_t)·Δd² + 1.0·진행방향 오차² + 40·(0.30−벽)² + 150·(0.45−장애물)² + 1.5·(직전 계획과의 차이)². |Δd| ≤ 0.28 m/정거장.
- DP로 끝까지(k=17) 가는 최소비용 경로 → 스플라인 평활(여유 위반 시 직선 보간) → 속도 프로파일.
- **막힘 계층**: 18정거장 못 가면 BLOCK → 빠듯한 기준 C_TIGHT 0.142(여유 약 1 cm)로 재탐색(TIGHT). 이때 벽 거리는 라이다 원점(벽 포함, 1 s 기억)의
  1 cm 거리표(±3.5 m)로 계산, 지도값 −0.03 ~ +0.02로 제한(라이다가 그 면을 본 경우만; 박스-벽 게이트가 지도에서 ~2 cm 좁게 잡혀 정지하던 문제 해결).
  TIGHT 구간(여유 < C_HARD)과 앞뒤 1.6 m(TIGHT_PAD)만 0.2 m/s. BLOCK이면 0.5 m/s 이하, 막힌 지점 0.35 m 앞 정지.
  여전히 막혀(k ≤ 3) 0.6 s 이상 정지 → Hybrid A* 탈출(목표 = 레이스라인 앞 1.6~6 m 중 여유 ≥0.25 지점, 3 s 한도, 프리미티브 0.2 m, 곡률 ±1/0.6·±1/1.2·0, 후진 비용 2, 전환 비용 1).
  명령 > 0.15 m/s인데 1.2 s 정지 → 탈출 시도, 실패 시 0.9 s 후진(−0.3 m/s).

### 6-6. Controller (race_driver.py control_step, 40 Hz)
- Pure pursuit(후륜축 기준, base_link 뒤 0.12 m): κ = 2·sinα / L_d, ω = v·κ (어댑터가 δ = atan(L·κ)로 변환), |κ| ≤ 1/0.56.
- L_d = clip(0.25 + 0.55·max(|v|, 0.8·v_ref), 0.35, 0.85) × (0.6 + 0.4·여유비), 최소 0.22(TIGHT)/0.28.
- 속도 프로파일: v ≤ min(1.0, √(2.2/κ), 0.35 + 0.65·여유비) → 뒤→앞 감속 1.8 m/s², 앞→뒤 가속 2.0 m/s². 명령은 min(v_ref, √(2.2/|κ|)), 방향 오차 > 1.4 rad면 0.3.
  **2026-10-07부터 기본 = 감속 없음**: 여유비 항(0.35+0.65·여유비)과 TIGHT 0.2 m/s를 끈다(곡률 제한, BLOCK 0.5·정지는 유지). 예전 동작은 `race_driver.py --slow`. ifac_roboracer_obstacles_1에서 무충돌, 랩타임 단축 확인.
  여유비 = min(clip((벽−c)/(0.28−c)), clip((장애물−c)/(0.40−c))).
- 계획(cg_plan)·제어(cg_ctrl)·센서(cg_sens) 콜백 그룹 분리 + MultiThreadedExecutor(4), TF 리스너 전용 스레드.
  (단일 스레드였을 때 계획이 제어를 막아 지연된 자세로 장애물이 번지던 문제 → 가장 큰 개선)

### 6-7. 출발·정지·랩·표시
- 출발: 단계별 = /race/go 구독(go.py 0.1 s, `ros2 topic pub --once /race/go std_msgs/msg/Empty` 0.7 s). `--enter`(exam.py) = 엔터, `--go` = 즉시(테스트).
- 정지: rclpy 시그널 핸들러 비활성(SignalHandlerOptions.NO) → Ctrl+C를 KeyboardInterrupt로 받아 속도 0을 10회 발행 후 종료(플러그인이 마지막 명령을 유지하므로 필수).
- 랩: 레이스라인 인덱스가 90 % 이후 → 10 % 이전으로 넘어가면 1랩(출발 5 s 이내 제외), `=== LAP n: xx.xs ===`(sim time, GUI 실행 시 RTF ≈ 1.0).
- 드라이버는 시작 시 불러온 지도를 /map(transient local), map→odom 항등 static TF, 레이스라인을 /race/raceline으로 발행 → 저장 지도로도 RViz 표시.
- 상태 줄: `[t] lapN s=진행거리 v=실제/명령 o=횡편차 clr=경로 최소여유 obs=장애물점수 BLOCK/TIGHT k=도달정거장(17=전부) plan=계획ms`.

### 6-8. 주요 파라미터 요약
| 구분 | 값 |
|---|---|
| 매핑 | 0.025 m, 60×60 m, log-odds −0.4/+0.9, [−2, 3.5], 지연 5스캔 |
| 레이스라인 | 벽 여유 0.30, 곡률 1.25(채택 ≤1.7), 박스 분리 1.4 m, deseam 1.2 m |
| 회피 DP | 0.3 m × 0.04 m, 박스 여유 0.45, 곡률 1.5/1.75, c_hard 0.165/0.142/0.12 |
| 장애물 인식 | WALL_TOL 0.22, 기억 3 s, 범위 5.5 m, KD-tree 0.3 m 이내 |
| 로컬 계획 | 10 Hz, 0.4 m × 18, ±1.6 m(0.08) + 능선 6, C_HARD 0.165, C_TIGHT 0.142, DO_MAX 0.28 |
| 비용 가중치 | W_DEV 0.6, W_DO 3, W_DO_TIGHT 80, W_HEAD 1, W_CLR 40(0.30), W_OBS 150(0.45), W_HYST 1.5 |
| 제어 | 40 Hz, L_d 0.22~0.85, V_MAX 1.0, A_LAT 2.2, A_ACC 2.0, A_DEC 1.8, V_MIN_CLR 0.35, V_TIGHT 0.2, TIGHT_PAD 1.6, V_BLOCKED 0.5 |

## 7. 결과 (sim time, 무충돌)
- Q1 기본 트랙 42.4 s/랩(처음 Nav2+TEB 92~99 s). 규정형 랜덤 장애물 맵(r1~r6, 박스 4~5개) 44.5~49.4 s, obs5 46.7 s, obs4(0.35 m 강제 게이트 2곳) 약 67 s.
- **Q2 방식(장애물 없는 지도 + 장애물 world, 매핑 없음, GUI 끔, 2026-10-14)**: 모두 무충돌·탈출기동 0.
  기본 트랙 q1 지도: 박스 r1~r6·obs5 43.2~47.8 s. 배포 `ifac_roboracer_obstacles_1` 6바퀴 42.8~43.8 s(장애물 최소 여유 0.04 m, 가장 빠듯).
  생성 트랙(`.sim_tmp/tk`, 장애물 3개 박스/판 혼합, 5바퀴): 복잡 c1 61.8, c2 55.7, c3 55.8(최소 여유 0.08), c4 60.6 / 단순 s1 57.6, s2 52.9 s.
  새 복잡 트랙 `cx_q1/cx_q2.world`(ws 루트)는 사용자가 직접 확인. Hybrid A* 탈출은 이 테스트들에서 발동 안 해 미검증.
  사용자가 직접 5바퀴 중 장애물 충돌·Hybrid A* 이상 목격(장애물 찍힌 ifac1 지도 사용 시로 추정, GUI 부하 가능성) — 재현 안 됨, 원인 미확정.
- 준비 90~140 s. Wi-Fi 끈 상태 완주, 리허설 트랙(~/Downloads/rehearsal_usb, 큰 트랙)에서 사용자 직접 검증.
- 한계: 위치를 시뮬 정답(odom)에 의존(실차는 위치추정 필요). 0.35 m 틈은 0.2 m/s 통과라 랩 증가. 장애물 9개처럼 촘촘한 배치(obs6)는 가끔 접촉 — 시험은 박스 3개라 대상 외.

## 8. 폐기한 방식과 이유
- Nav2 goThroughPoses/waypoint, followPath N랩 이어붙이기: goal checker가 루프(출발=도착)를 SUCCEEDED로 오판, trim_last도 무효 → "도착" 개념 의존 구조 전부 폐기.
- TEB followPath + spline 회피(archive/old_teb): Ackermann에서 infeasible 리셋 반복, 평균 0.45 m/s.
- AMCL 위치추정, cartographer 매핑: 위 6-2.
- TUM racing line 전환, waypoint 자동추출(skeleton): 반복 실패. 수동 웨이포인트 클릭: 준비 시간 부담 → 자동 레이스라인으로 대체.
- Frenet pure pursuit 회피(후진 반복/충돌), costmap 없는 pure pursuit(회피 불가).
- 장애물 스캔점 그림자 확장(비스듬한 면 그림자가 틈을 막음), 지도 박스셀을 장애물점으로 추가(래스터 오차로 틈 좁아짐).
- 회피 DP 1차(곡률 무제약)·출발선 고정점: 급커브/S자 꺾임 → 2차 DP + 고정점 이동.
- 출발 엔터/`touch go`: 사용자 요청으로 명령 실행(go.py)으로 변경.

## 9. 개발 중 해결한 주요 문제
- 플러그인 max_speed 0.45/0.5 상한 → 1.0. 차체 충돌박스 x/y 뒤바뀜.
- 단일 스레드 executor가 제어를 굶김 → 멀티스레드(가장 큰 개선).
- lattice 이산화로 좁은 틈 놓침 → 능선 노드. 격자 양자화 → KD-tree 정밀 거리.
- 박스-벽 게이트가 지도에서 좁게 잡혀 정지 → TIGHT 시 라이다 실측 1 cm 거리표. TIGHT 감속을 경로 전체 → 빠듯 구간 ±1.6 m로 한정.
- Wi-Fi 순단 시 DDS 탐색 실패/학교망 혼선 → ROS_LOCALHOST_ONLY=1, GAZEBO_IP=127.0.0.1 강제.
- 출발 pose x=−7e−06 지수표기를 argparse가 옵션으로 오인 → 고정소수점 전달. 출발 직후 가짜 LAP → 5 s 이내 무시.
- Ctrl+C 후 계속 직진 → 정지 명령 발행. Ctrl+R 리셋 시 유령 벽 → 지연 반영/폐기.
- exam.py 중단 시 매퍼/Gazebo 고아 프로세스 → 항상 정리(SIGHUP/SIGTERM 포함).
- 저장 지도로 시작 시 RViz 지도 없음 → 드라이버가 /map 발행. 큰 트랙 지도 잘림 → 60×60 m.
- 드라이버 시작 시 `AttributeError: 'Race' object has no attribute 'm2o'`(GUI 부하 때 발생): TF 리스너 스레드가 노드 전체 콜백을 돌려 초기화 중 /scan 이 먼저 처리됨 → TF 리스너를 `__init__` 맨 끝에서 시작(2026-10-09).

## 10. 테스트 하네스 (.sim_tmp/, gitignore)
- `batch.sh TAG world...`(결과 `.sim_tmp/batch_TAG.txt`), `pipeline_test.sh WORLD TAG RUNSEC MAPPATH`(env: RESET=1 리셋 포함, FV=매핑 속도, RUNSEC, GUI=1).
- `gt_follow.py`(GT odom으로 매핑 주행 대역), `collide.py WORLD SEC`(정답 위치 기준 충돌/최소 여유), `gtgrid.py`, `map_path.py`, `rand_world.py`(규정형 랜덤 world), `mix_world.py`(가운데/양옆 혼합), `flowB_test.sh`(단계별 실행 + Ctrl+C 정지 검증), `kill.sh`, `dx.sh`(컨테이너 실행, LOCALHOST 설정).
- Q2 방식: `q2_test.sh WORLD_ABS TAG MAP RUNSEC [드라이버 인자]`(매핑 없이 저장 지도 + 장애물 world, 결과 한 줄).
  `tk/gen.py NAME SEED complex|simple`(랜덤 트랙 Q1/Q2 world + 매핑 경로, 출발 (0,1)+x), `tk/tk_test.sh NAME`(GT 매핑→raceline→Q2 5바퀴, 결과 `tk/results.txt`).
  `plate_world.py SEED OUT`(기본 트랙 판 3개 랜덤), `cx/make_worlds.py`(cx 트랙). collide.py는 `*obstacle_N` 판도 판정.
- 시뮬 동시 실행 금지(같은 localhost 토픽 충돌). 테스트 중 사용자는 Gazebo 켜지 않기.

## 작업 원칙
- 파라미터 수정 시 관련 파일 전부 `git diff` 확인(sed 누락 버그 경험).
- 큰 변경 전 커밋/백업, 한 단계씩 검증 후 진행.
- 시험 준비 시간이 짧다는 것(5분)을 항상 고려: 명령은 짧게, 실패 시 대처가 바로 가능하게.

## 2026-10-15 실전 연습 결과 (화면 켬)
- 사용자 매핑 지도 + 배포 장애물 맵, 감속 없음: 판(−8, 1.15) 앞에서 막판 좌우 뒤집기(o −0.04→−1.10)로 반복 충돌. 화면 꺼도 충돌.
  같은 트랙·장애물이라도 지도(매핑할 때마다 수 cm 차이)에 따라 비킬 방향 결정이 바뀜 → 감속 없음은 지도 운에 좌우됨.
- 계획 시간: q1 화면 끔 99 ms → 사용자 지도 balanced 191 ms, 화면 켬 222 ms, performance 114 ms(발열로 사용자가 balanced 유지).
- `--slow`(화면 켬, 사용자 지도): 배포 맵 5바퀴 + r1~r6·p1 무충돌, 44.4~49.6 s → **Q2는 `--slow` 권장**.
- 충돌 후 탈출 실패: 장애물에 닿은 상태라 시작부터 충돌 판정 → Hybrid A* 즉시 실패, 후진 검사도 "공간 없음". (충돌 시 랩 초기화라 우선순위 낮음)
- 차체: 배포본 충돌박스 0.19(앞뒤)×0.31(좌우) → Gazebo 차 폭 0.31인데 플래너는 0.265(원 반경 0.1325), collide.py도 0.26으로 판정. 미수정.
- 회피 방향 유지(장애물 덩어리가 4 m 안에 들어오면 좌/우 기록, 지나갈 때까지 반대쪽 W_SIDE 30 벌점) — 화면 끔 배포 맵 3바퀴 무충돌, 화면 켬 배포 맵 2바퀴째 충돌.
  사용자가 새 지도 + 감속 없음 주행 무충돌 확인 → **2026-10-17 채택·커밋(39f870f)**. 이전 코드 백업 `.sim_tmp/race_driver_side2.py`는 같은 내용.
- 실패한 시도(되돌림): 시험형 하드 맵(gate 유형이 트랙을 거의 막아 비현실적) — 규정 밖 배치 만들지 말 것. 넓은 쪽 우선 방향 선택 — 충돌.
- 연습용 장애물 모델 `models/obstacle_box/{box_040,box_065,plate_08,plate_10,plate_12}.sdf`(커밋됨). spawn 은 `export ROS_LOCALHOST_ONLY=1` 필요.

## 다음 할 일
- 시험 직전 `maps/exam/` 비우기(최종 공지: 기존 매핑 파일 삭제 후 재매핑).
- 사용자가 본 Q2 충돌·Hybrid A* 이상의 재현 조건 확인(지도, world, 바퀴, 로그 문구). 미확인 상태에선 코드 수정 안 함.

## 2026-10-17 USB 모의시험
- 사용자 USB(SME1004, 호스트 `/media/mksung0428/SME1004`)에 `exam/Q1/track.world`(기본 트랙), `exam/Q2/obstacle_1~3.world` 저장(연습용으로 유지).
  obstacle_1 = 배포 맵, 2·3 = 같은 판 3개를 커브 출구 직후 레이스라인 위에 배치(한쪽 틈 ≥0.33, 다른 쪽 ≥0.45). 사용자가 직접 주행해 정상 확인.
- 시험장 절차: USB 폴더째 `cp -r`로 ws에 복사 → `world:=$PWD/Q2/파일.world`. world 파일이 ws에 없으면 Gazebo가 오류 없이 빈 세계를 띄움.
- 시험 명령 정리 PDF: `~/Documents/limo_exam_commands.pdf`(가로, 8 pt, 흑백, git 미포함). 지도 이름 mingyumap.

## 2026-10-21 시험 당일 수정 (Q2는 `--slow`로 실행)
- 회피 방향 결정: SIDE_COMMIT 4.0→5.5. 경로가 장애물 덩어리 한쪽 끝 바깥을 지날 때만 결정한다(일부만 보인 덩어리 중앙 기준으로 정하면 틀린 쪽으로 확정 → 1 m 앞 뒤집기 → obstacle_3 충돌). 이미 옆/뒤에 있는 덩어리는 새로 결정하지 않는다.
  hey 지도 + obstacle_1, `--slow` 5바퀴 무충돌(HEAD는 2바퀴째 충돌·갇힘).
- 막힘 탈출: 붙은 물체는 라이다 최소거리 0.12 m 안이라 안 보여서 Hybrid A*가 같은 전진 경로를 반복했다. 막힌 쪽에 가상 장애물 8 s, 기동이 정지하면 즉시 후진,
  후진 검사가 실패해도 조향 후진(대기 금지), 연속 막힘이면 후진 0.9/1.6/2.3 s. 판 옆면 정면충돌은 약 12 s 만에 탈출. 판 끝–벽 틈에 가로로 끼인 자세는 여전히 실패.
- 테스트: `.sim_tmp/stuck_test.sh TAG "x y yaw" [인자]`(충돌 자세로 스폰해서 탈출 확인. gz model 순간이동은 odom이 안 따라와 사용 불가).

# 기말 (실차 LIMO Pro, 2026-10-25 시작)
중간고사(시뮬)는 1등으로 끝났다. 기말도 목표는 1등. 15주차 수업 시간이 본 시험이고, 최대한 빨리 완성해 두는 게 방침이다.
팀은 3명이지만 사용자가 혼자 다 한다(역할 분담은 신경 쓰지 않음).

## 규정 (스모공실험_OT.pdf, Roboracer 방식)
- 트랙 약 8×22 m, 최소 폭 1 m. 1단계 매핑·연습(**매핑 중 알고리즘 테스트 금지**) → 예선 → 본선.
- 예선: 단계당 4분 이내, Q1→Q3 순서, 사이에 buffer lap 1바퀴. Q1 장애물 없이 무충돌 3바퀴, Q2 랜덤 정적 장애물 2개 회피하며 무충돌 3바퀴,
  Q3 1분 주행 최소 랩타임. 전 과정 Fully Autonomous. 순위 = FA → 통과 예선 수 → 마지막 예선 기록.
- 본선: 일대일, 10랩(8강 이후 20랩) 먼저 완주하면 승리. 정적 장애물 3개(팀당 1개 + 심판 1개, 우리가 하나 놓는다), 선두가 절반 돌면 제거.
  LIMO PRO 2대를 번갈아 써서 2번 대결. 나머지는 https://2026ifac-roboracer.com/kr/rules.html
- 페널티: 사람 개입하면 랩 무효. 정적 장애물에 닿으면 진행 중인 랩 무효(트랙에 살짝 닿는 건 유효). re-localization용 initial guess 전송은 허용.
- **로봇에서는 github와 docker만 사용.**

## 하드웨어·환경 제약
- LIMO Pro, ROS2 humble, **Ackermann 모드 고정**. `~/Downloads`의 LIMO_Start_Manual.pptx와 [WeGo] LIMO 교재.pdf는 구형 LIMO(ROS1) 기준이라 참고만 한다.
- 실차는 **수요일 4시간만** 쓸 수 있다 → 노트북에서 개발하고 수요일에는 검증과 데이터 수집만 한다.
- **LIMO는 여러 대를 공용으로 돌려 쓴다(팀마다 정해진 로봇 없음) → 로봇 호스트의 코드·설정·패키지는 절대 수정 금지.**
  우리 건 전부 우리 docker 컨테이너 안에서만 돌리고, 끝나면 흔적 없이 정리한다. 매번 다른 로봇이라 빠른 셋업과 로봇별 보정(조향 트림 등)이 필요하다.
- 로봇 인터넷(github, Docker Hub 접근), 조교 이미지 사용 여부, 연산 위치(노트북 RViz·initial guess 가능 여부),
  하드웨어 드라이버를 호스트 것으로 쓰는지는 아직 모른다 → 첫 수요일에 확인.

## 계획
- 시뮬과 가장 크게 다른 점: odom이 정답이 아니다 → 매핑은 SLAM(Cartographer와 slam_toolbox를 bag으로 비교),
  위치추정을 새로 만든다(레이캐스팅 파티클 필터, AMCL은 백업). raceline, 장애물 인식, local planner, pure pursuit는 유지하고 실차 기준으로 다시 튜닝.
- 추가할 것: 상대 차(움직이는 물체) 추적과 추월, Q3 고속 모드, Dockerfile 배포(ARM64), 로봇별 보정 파일. `ROS_LOCALHOST_ONLY=1` 강제는 실차에서 해제 필요.
- 일정: 0주차(지금) 수집 스크립트, Dockerfile, Gazebo 실차화(치수, odom 노이즈) → 1주차(수) 정찰: 토픽·TF·소스 수집, 수동 주행 bag, 응답·지연 측정
  → 2주차 SLAM·위치추정, 저속 Q1 → 3주차 Q1 속도 올리기, Q2 → 4주차 Q3, 반복 신뢰성 테스트 → 5주차 2대 주행, 추월 → 이후 코드 동결, 실전 리허설.
- 로봇 안 소스는 tar로 노트북에 가져와 msg/description만 빌드한다(bag 재생, RViz용). 로봇 이미지는 ARM64라 노트북에서 직접 실행하지 않는다.

## 기말 OT 내용 (2026-10-28) — 실습 플랫폼 2종
- **시험은 LIMO Pro**(Ubuntu 22.04, ROS2). Pro가 3대뿐이라 실습엔 **구형 LIMO(Jetson Nano, Ubuntu 18.04, ROS1)**도 쓴다.
  구형은 조교가 ROS2를 쓸 수 있게 만든 docker 컨테이너가 들어 있다. 확보 로봇 7대 / 10개 조, 로봇마다 주행 상태가 다르다.
- 수업(실습): 수요일 18~22시. 접속은 같은 Wi-Fi에서 SSH 권장(키보드·마우스 USB, HDMI 연결도 가능). 사용법은 첫 실습 때 조교가 설명.
- 최고속도 1 m/s 고정 → 승부는 조향·경로 생성·장애물 회피.
- 취급: 반드시 **바닥에서**(책상·의자 위 금지). 전원 버튼은 **살살 길게**(세게 누르면 함몰 → 분해 수리). 끌 때는 `sudo shutdown now` 또는 GUI 종료.
  배터리 선은 커넥터를 잡고 뺀다(선 당기면 보드에서 빠짐). 충전 완료(파란불) 즉시 분리, **충전하면서 주행 금지**, 잔량 부족하면 조교가 여분 배터리로 교체.
  구형 LIMO는 전용 충전 어댑터 챙기기. 화면 안 나오면 HDMI 재장착(자주 빠짐). 상자·조종기·로봇 번호(예 1253) 일치 확인. 고장 나면 바로 보고.
- 모드: 바퀴의 빨간 노브를 돌려 주황불 = 4륜(차동) 모드 → 쓰면 안 됨. 노브가 올라온 상태(뒷바퀴 고정) = **Ackermann**인지 매번 확인.
- 조종기: 왼쪽 위 SW 스위치를 **가운데**에 둬야 조종기로 움직인다(위로 올리면 안 먹음). 왼쪽 스틱 전후진, 오른쪽 스틱 조향.

- 매뉴얼(LIMO_Start_Manual.pptx, 구형 LIMO): 전원 버튼 **짧게 누르면 프로그램 일시정지**, 길게 = 켜기. 앞 LED 녹색 = Ackermann, 황색 = 4륜/트랙, 적색 = SW 정지, 적색 점멸 = 배터리 부족.
  빨간 걸쇠를 올리고 30° 돌려 고정 = Ackermann. 조종기 **SWB 가운데 = 수동, 위 = 코드(/cmd_vel) 제어**(OT의 "SW 가운데"가 이것). SWD = 차동/메카넘.
  블루투스 앱에 Ackermann 조향 0점 보정 있음. "전진이 안 되면 Steering Gear Calibration". 배터리 12 V 5200 mAh, **주행 약 40분**.
  구형 치수 322×220 mm, 휠베이스 0.20, 윤거 0.175, 최소 회전반경 0.4 m, 라이다 EAI X2L, Jetson Nano 4 GB(A57 4코어). NoMachine 계정 wego/wego.
  교재의 ROS1 네트워크 설정은 ~/.bashrc 수정 방식 → 공용 로봇이라 금지, 세션에서 export만.

## 알고리즘 결정 (2026-11-04)
- 로봇 안: 조교 드라이버(스캔·odom·cmd_vel) + 우리 컨테이너. 코드는 토픽·프레임·차량 치수를 **로봇 프로파일(yaml)**로 받아 LIMO/Pro 공용.
- 매핑: 로봇에선 수동 주행 bag(/scan /odom /imu /tf /tf_static)만 기록 → 노트북에서 slam_toolbox(1순위)·Cartographer 오프라인 비교 → pgm/yaml + _traj.csv → raceline.py 그대로.
- 위치추정: 자체 파티클 필터(likelihood field, ±90° 라이다 대응) → TF map→odom. 백업 nav2_amcl 단독 실행.
- Global: raceline.py 유지(실차 치수, 트랙 폭 1 m 기준 여유 재조정). Local: lattice 유지. 제어: pure pursuit + 지연 보상(예측 자세) + 로봇별 조향 트림.
- 연산 위치: 계획이 노트북에서 100~200 ms → Jetson Nano에서 10 Hz 불가 가능성. 첫날 측정해서 로봇 탑재 / 경량화 / 노트북 연산(Wi-Fi 지연) 중 결정.
- 본선(상대 차)·Q3 고속 모드는 Q1·Q2 안정화 후.

## 실차 인터페이스 (공개 소스 기준, Pro에서 같은지 recon으로 확인 필요)
- 참고 소스: `/home/mksung0428/Downloads/LIMO_GAZEBO/ref/`(ws 밖, git 미포함)에 agilexrobotics/limo_ros2(humble, humble-dev), limo-doc. 구형 LIMO용(2023).
- `/cmd_vel` Twist(Ackermann): 드라이버가 r = v/ω → 중심 조향각 atan(L/r) → 안쪽 바퀴각으로 변환, 안쪽 28°(0.4887 rad)로 제한 → 최소 회전반경 약 0.46 m.
  race_driver 출력(ω = v·κ)과 그대로 호환된다. 휠베이스 0.20 m, 윤거 0.172 m(시뮬 ackermann.xacro는 0.24).
- `/odom`(nav_msgs, 50 Hz 제어), `pub_odom_tf`가 true면 TF odom→base_link. `/imu`(MPU6050), `/limo_status`.
- 라이다 YDLidar: 8 Hz, **angle ±90°(앞쪽만)**, 0.1~12 m, frame `laser_frame`, URDF상 base_link 앞 0.103 m. 시뮬은 8 Hz, ±120°, 0.2~8 m.
- 설계: 매핑 = teleop + slam_toolbox/Cartographer → pgm/yaml + _traj.csv → raceline.py 그대로. 위치추정 = 파티클 필터(신규, TF map→odom).
  race_driver 실차 모드 = 항등 map→odom 미발행, 프레임·차량 파라미터 설정화, RACE_REAL=1. 노트북은 RViz와 initial guess만.
- **실차 흉내 시뮬**: `ros2 launch limo_car roboracer_sim.launch.py real:=true` (기본 false = 중간고사 시뮬, URDF 동일 확인).
  휠베이스 0.20, max_steer 0.41(중심각), 라이다 188점 ±90° 0.1~12 m σ0.015, IMU `/imu`, 플러그인 정답 위치는 `/odom_gt`(TF 없음),
  `sim_wheel_odom.py`가 오차(v ×1.03, ω ×0.96, 편향 0.004 rad/s, 잡음)를 넣어 `/odom` + TF odom→base_link 발행.
  검증(2026-10-25): hello 지도 `--global-only` → 9 m 만에 위치 오차 0.31 m, 첫 커브에서 벽 충돌 → 위치추정 필수.
  시뮬 정리는 `docker restart limo_gazebo_humble`이 확실하다(`pkill -f gzserver`를 bash -c 안에서 쓰면 자기 셸이 먼저 죽음).
- 실차 스크립트: `scripts/real/recon.sh`(정찰, 로봇 무변경). 수요일 첫날 = 연결 → recon → 수동 조종 확인 → 트랙 저속 bag 1개 → 정리.

## 2026-11-04 LIMO Pro 첫 실습 (정찰 결과)
- 접속: 폰 핫스팟(아이폰 172.20.10.x)에 로봇·노트북 연결 → `ssh wego@IP`(비번 wego). IP는 재연결 때마다 바뀜(.8→.9), 로봇에서 `hostname -I`.
  로그인 시 환경 메뉴 → `1)` Global(Conda 금지). 비대화 ssh는 `echo 1 | ssh ...`. 핫스팟+USB 동글은 ping 0.3~1.7 s, 전송 1~6 KB/s → 대용량은 USB 메모리로.
- 로봇: Ubuntu 22.04 aarch64 Jetson(tegra 5.15, 6코어, RAM 7.4 GB), 호스트에 ROS2 humble + `~/wego_ws`. docker 있으나 이미지·컨테이너 없음, wego는 docker 그룹 아님(sudo 필요).
- 드라이버 실행(조교 방식): `export ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash; ros2 launch wego teleop_launch.py`
  = URDF + limo_base_ackerman(ns limo, pub_odom_tf false) + Orbbec 카메라 + ydlidar + robot_localization EKF(limo_ekf.yaml, 30 Hz, 2D, odom+imu). `~/limo_ros2_start_shortcut/setup.bash`는 chmod 777 → 실행 금지.
- 토픽: 명령 **`/limo/ack_cmd`(ackermann_msgs/AckermannDrive)**, `/cmd_vel` 없음. 드라이버가 steering_angle/1.215 후 ±0.42 클램프 → 실측 보정 필요.
  `/scan` 10 Hz, `/imu` 100 Hz, `/odom` 50 Hz, `/odometry/filtered` 30 Hz, `/tf` 50 Hz(bag 기준), `/limo_status`(motion_mode 1=Ackermann, control_mode 3=조종기 추정, 12.4 V), `/set_pose`.
- 라이다: YDLIDAR **Tmini Plus**, ±110°, 248점(0.89°), 10 Hz, frame laser_link, range 0.01~64(invalid=0 가능 → 직접 필터). 장치 `/dev/ydlidar→ttyUSB0`, 모터보드 `/dev/ttylimo→ttyTHS1`.
- 드라이버 odom 버그(limo_ackerman_driver.cpp publishOdometry): vx=R·sin(ω), vy=R(1−cos ω)에 각속도 ω를 각도로 사용 → 회전 시 가짜 linear.y·위치 오차. 우리 쪽에서 v + IMU 자이로로 직접 적분할 것.
- 시작 직후 "Invalid motion mode" 경고 1회는 상태 프레임 수신 전이라 무해.
- 큰 소스 tar(104 MB gzip) 중 모터보드·라이다 동시 checksum 오류 → 라이다 Device Failed. 드라이버 재시작 후 정상. 주행/기록 중 대용량 작업 금지.
- 소스: `ref/limo_pro/`(코드·설정만 149 KB: limo_ros2, wego, wego_msgs, ydlidar_ros2_driver, wego_2d_nav, robot_localization). bag은 `ws/bags/real/`(gitignore).
- bag1(/tmp, 229 s, 32 MB, 수동 주행)은 핫스팟이 너무 느려 못 옮김.
- **결정(2026-11-04): bag을 노트북으로 옮기지 않는다**(전송이 너무 느림). 매핑·SLAM은 로봇 안 우리 컨테이너에서 실행하고
  결과물(pgm/yaml/_traj.csv, 수백 KB)만 가져온다. SLAM 비교·튜닝은 로봇에서 bag 재생으로 한다. 노트북 개발은 시뮬 real 모드로.

## 기말 실습 공지 (26_스모공실험_기말실습공지.pptx, 2026-11-04)
- 로봇 7대 중 2대는 시험용 → 실습은 **LIMO1(구형, Jetson Nano) 4대 + LIMO Pro(Jetson Orin Nano) 1대**. Pro는 팀마다 최소 1회.
  18~20시/20~22시 5팀씩(**팀당 2시간**), 주차마다 1·2분반 교대. F1 트랙은 A room.
- **날마다 LIMO1 또는 Pro를 쓰게 되고 둘의 라이다가 다르다 → 조교: 두 라이다 모두 고려해서 알고리즘을 짤 것.**
  Pro = YDLIDAR Tmini Plus(±110°, 248점, 10 Hz). LIMO1 = 매뉴얼상 EAI X2L(조교 이미지 기준 각도·점수·주기 미확인 → 첫 LIMO1 실습에서 확인).
  → 라이다 각도 범위·점 수·주기·range·frame을 로봇 프로파일 yaml로 받고, 알고리즘은 고정 점 수/각도에 의존하지 않게 작성.
- 규칙: 코드는 로봇 `~/Documents` 안에만, 의존성 설치는 docker 컨테이너 안에서만. **실습 후 모든 docker 이미지·코드 삭제 → github·Docker Hub로 배포.**
- bringup: Pro = 호스트 `ros2 launch wego teleop_launch.py`. LIMO1 = 조교 이미지 컨테이너에서 같은 launch:
  `sudo docker run -it --name limo_humble --network host --privileged --device=/dev/ttyTHS1:/dev/ttyTHS1 --device=/dev/ttyUSB0:/dev/ttyUSB0 -v /dev/bus/usb:/dev/bus/usb -v /home/agilex/Documents:/home/agilex/Documents yspark98/limo1_humble:latest bash`
  → `cd /home/agilex/Documents/limo_basic_ws; source install/setup.bash; ros2 launch wego teleop_launch.py`. 원본 https://github.com/minho0/limo_basic
- 토픽(공지): /scan, /imu, /odom, /odom/filtered(Pro 실측은 /odometry/filtered), /tf, /tf_static, /camera/color/image_raw. 카메라는 연산 고려해 빼는 것 권장.

## 트랙 환경 (사용자 전달, 2026-11-05)
- 차선 없음. **벽 = F1TENTH/Roboracer식 주름 덕트(지름 약 30~40 cm, 회색)**, 바닥은 일반 바닥 + 초록 인조잔디 혼합. (사용자 사진, 주황색 예시와 같은 형태)
  덕트 특성: 높이가 라이다보다 충분히 높아 확실히 찍힘, 표면 주름 → 라이다 점이 톱니처럼 수 cm 요철, 원통이라 라이다 높이에서 맞는 면은 최대 폭 지점보다 1~2 cm 안쪽(무시 가능),
  가벼워서 차가 밀면 움직임, 구간 이음·끝부분 틈으로 바깥(사람·책상) 보일 수 있음, 직선이 아니라 구불구불한 경계.
- **라이다 높이 < 호스 높이**(사용자 확인) → 라이다 평면이 호스를 맞힌다. 남은 확인: 검은 고무면 반사로 점 누락되는지(거리별),
  라이다가 바닥에 가까워 기울기·잔디 높이로 바닥이 찍히는지, 호스 이음매 틈으로 바깥이 보이는지.
- 바닥 재질별 미끄럼·바퀴 odom 스케일·조향 응답 차이 → 위치추정은 IMU 자이로·라이다 비중↑, 재질별 보정 필요할 수 있음.

## LIMO1 vs Pro 인터페이스 (조교 공개 저장소 minho0/limo_basic = LIMO1용, `ref/limo_basic/`에 clone, 2026-11-05)
| 항목 | LIMO1 (limo_basic) | LIMO Pro (11-04 실측·소스) |
|---|---|---|
| 베이스 launch | limo_base.launch.py(limo_base, ns limo, ttyTHS1) | limo_base_ackerman.launch.py(limo_ackerman_base, ns limo, ttylimo→ttyTHS1) |
| 명령 | **`/cmd_vel` Twist**(r=v/ω → 안쪽 바퀴각, 28° 제한) | **`/limo/ack_cmd` AckermannDrive**(steering÷1.215, ±0.42) |
| 라이다 | YDLIDAR 삼각측량형(lidar_type 1, 115200, 3K), **±90°, 8 Hz, 0.1~12 m** → 약 188점 | Tmini Plus, ±110°, 10 Hz, 0.01~64 m, 248점 |
| 공통 | /scan(laser_link), /odom, /imu, /limo_status, EKF(robot_localization, 설정 거의 같음), 휠베이스 0.20, pub_odom_tf false | |
| 카메라 | astra dabai | orbbec astra_stereo_u3 |
- 기존 시뮬 real 모드(±90°, 8 Hz, 188점, 0.1~12 m)는 사실상 LIMO1 사양과 같다 → LIMO1 프로파일로 사용, Pro 프로파일 추가 필요.

## ▶ 기말 다음 할 일 (2026-11-05 정리, 다음 실습 = 다음 주 수요일, 팀당 2시간, LIMO1/Pro 중 무엇일지 모름)
목표: 실습 날은 "셋업 → 측정 → 매핑 → 저속 주행 시도 → 정리"를 명령 몇 줄로. 개발은 전부 노트북에서 미리.
기대치: 다음 주 = 셋업·보정·매핑 확실히 + 저속(0.3~0.5 m/s) Q1 시도. 시험 수준은 2~3회차 이후.
우선순위: **1 → 3 → 4 → 8 (최소 세트, 7~10 h)** → 2 → 5 → 6 → 7 (전체 20~30 h).

1. ✅ **(2026-11-05 완료, b7328cc)** **로봇 프로파일** `config/robots/limo1.yaml`, `limo_pro.yaml`(0.5 h): 라이다(각도·점수·주기·range·frame), 명령 토픽/형식(Twist|AckermannDrive),
   휠베이스 0.20, 조향 한계, 차체 크기. 모든 스크립트가 `--robot` 으로 읽음. 스캔은 메시지의 angle_min/increment/len 그대로 해석(고정 점수 가정 금지).
2. ✅ **(2026-11-05 완료)** `roboracer_sim.launch.py real:=true robot:=limo1|limo_pro [ekf:=true]`. Pro: 라이다 ±110° 10 Hz 248점, `/limo/ack_cmd`만(sim_pro_ack.py:
   ÷1.215·±0.42, 실제 중심각=보드값×1.215 가정, 0.5 s 명령 끊기면 정지), sim_wheel_odom model=limo_pro(드라이버 odom 버그 재현, 회전 시 linear.y), IMU는 /imu_sim→/imu로 실차 공분산 넣어 중계.
   EKF(ekf:=true, 로봇 yaml 원본 config/ekf_limo1|limo_pro.yaml)는 시뮬에서 NaN(원인 미확정) → 기본 끔, TF는 sim_wheel_odom. **실차에서 /odometry/filtered 값이 NaN 아닌지·EKF가 odom→base_link TF를 내는지 확인 필요(우리 TF와 충돌)**.
   측정 스크립트 `rt_common.odom_speed`: Pro 버그 역산 v = |(vx,vy)|·ω/(2 sin(ω/2)) (검증 0.3188 vs 기대 0.318). 시뮬 Pro: speed_scale 0.99, odom_scale 0.96, steer_scale 0.86.
   시뮬 Pro 라이다가 ±101° 밖에서 자기 차체를 0.10~0.17 m로 찍음 → `scan_valid`에 차체 안 점 제거(프로파일 vehicle 크기 + self_margin 0.03). 실차도 확인할 것.
   덕트 트랙 `src/limo_ros2/limo_car/worlds/duct/make_duct_track.py` → `duct_track.world`(+png): 중심선 48.7 m, 폭 0.97~1.7 m(오른쪽 위 좁은 S자 1.0 m),
   덕트 지름 0.35 m 주름(0.175/0.163, 0.125 m 마디 762개), 6 m마다 3 cm 틈, 바깥 3 m 방 벽, 출발 (0,1)+x. RTF 0.97. 실행: `world:=$PWD/src/limo_ros2/limo_car/worlds/duct/duct_track.world`.
   원래 계획:
   **시뮬 Pro 모드**(2~3 h): `roboracer_sim.launch.py real:=true robot:=limo_pro` → ±110° 10 Hz 248점, `/limo/ack_cmd` 입력(÷1.215, ±0.42 흉내),
   드라이버 odom 버그 재현 + EKF(limo_ekf.yaml). 기존 real 모드 = LIMO1 사양. 추가로 호스 벽(낮은 원통) 시험형 트랙 world(8×22 m, 폭 ≥1 m), 검은 면 점 누락, 잔디 미끄럼.
3. ✅ **(2026-11-05 완료)** `rt_common.py`(공용) + `check_sensors.py`·`calib_steer.py`(--mode straight|circle)·`calib_speed.py`·`check_hose.py`. 프로파일 calib에 odom_scale 추가.
   시뮬 real(limo1) 검증: 센서 점검 정상, 속도 0.3 명령 → 라이다 0.311(GT 0.304, 오차 2 %), 지연 0.15 s, 직진 트림 0, 원 주행 steer_scale 0.84(시뮬 차가 명령보다 덜 꺾임 → 시뮬 특성, 반경 0.77 m @0.3 rad).
   limo_pro(AckermannDrive)는 시뮬 컨테이너에 ackermann_msgs 없어 미검증(로봇엔 있음). 원래 계획:
   **측정 스크립트** `scripts/real/`(2 h, **docker 없이 로봇 호스트 기본 ROS(rclpy)로 실행 가능**, 결과는 숫자만 출력, bag 불필요):
   `check_sensors.py`(토픽 주기·라이다 사양·배터리), `calib_steer.py`(고정 조향 원 주행 → 반경 → 조향 스케일·좌우 트림),
   `calib_speed.py`(명령 vs 실제 속도, 지연; 일반 바닥/잔디 따로), `check_hose.py`(거리별 호스 점 수). LIMO1=/cmd_vel, Pro=/limo/ack_cmd 둘 다 지원.
4. ✅ **(2026-11-05 거의 완료)** `docker/robot/`(Dockerfile, fastdds_udp.xml, limo_msgs), `scripts/real/setup.sh`·`teardown.sh` 커밋·GitHub push 완료(e3d6902까지).
   ARM64 이미지 `tjdalsrb0428/limo-robot:v1` 노트북에 빌드(에뮬레이션 9분, aarch64에서 limo1·limo_pro 명령·limo_msgs·slam_toolbox 확인). x86 테스트 빌드로 UDP 전용 DDS 통신 확인.
   USB 백업 `/home/mksung0428/limo-robot_v1.tar`(536 MB, `sudo docker load -i`). 노트북 qemu-user-static·binfmt-support 설치됨(재부팅 유지).
   Docker Hub push 완료(v1, arm64, 562 MB). **남은 것: 로봇에서 setup/teardown 첫 실행 검증.** 원래 계획:
   **배포**(3~5 h): `docker/Dockerfile.robot`(ARM64, ros:humble + slam_toolbox, robot_localization, ackermann_msgs, numpy/scipy/skimage, limo_msgs 빌드, **코드는 넣지 않음**)
   → Docker Hub **`tjdalsrb0428/limo-robot`**(새 public 저장소. 기존 `tjdalsrb0428/limo`의 중간고사 x86 이미지 gazebo_humble_final/backup은 건드리지 않기) + USB 백업 `docker save` tar.
   노트북 docker는 tjdalsrb0428로 로그인돼 있음. **ARM64 에뮬레이션 미설치** → `docker run --privileged --rm tonistiigi/binfmt --install arm64`(사용자 승인 대기 중, 재부팅 시 재실행). push 전 사용자 확인.
   `scripts/real/setup.sh`(~/Documents에 git clone → pull → 컨테이너 실행: --network host --privileged, 장치 ttyTHS1/ttyUSB0, ~/Documents 마운트, sudo docker),
   `scripts/real/teardown.sh`(컨테이너·이미지·코드·Wi-Fi 프로파일 삭제). private 저장소 clone = 사용자가 만든 읽기 전용·단기 GitHub 토큰을 비밀번호 칸에 입력(저장 안 함).
   네트워크: 노트북 RViz 쓰려면 드라이버를 `ROS_LOCALHOST_ONLY=0` + 팀 고유 `ROS_DOMAIN_ID`로 직접 실행하는 명령 준비(조교 스크립트는 LOCALHOST_ONLY=1).
5. ✅ **(2026-11-05 완료) 매핑 = 자체 `scripts/real/loop_mapper.py`** (odom 자세로 스캔 키프레임(0.1 m/5°) 수집, TF는 스캔 시각까지 대기 처리 →
   끝에서 마지막 2 m 스캔을 처음 4 m 스캔에 ICP(인라이어≥0.5, 오차≤5 cm) → 회전 보정은 누적 회전각 비율, 위치 보정은 거리 비율로 궤적에 분배 → log-odds 지도 재작성, 0.025 m).
   사용: `python3 loop_mapper.py maps/real/NAME --robot limo_pro [--own-odom] [--sim]` → 한 바퀴 후 출발점 근처(2.5 m 안) 정지 → Ctrl+C → `raceline.py maps/real/NAME.yaml`.
   odom: `odom_tf.py`(바퀴 속도(Pro 버그 역산·odom_scale) + IMU 자이로, 시작 2 s 편향) → TF odom→base_link, /odom_race. 로봇 EKF TF가 있으면 --own-odom 쓰지 말 것(TF 충돌).
   **시뮬 덕트 트랙 비교(정답 덕트까지 벽 칸 오차 중앙값/90 %)**: loop_mapper 0.09/0.17 m(루프 닫힘 OK) > Cartographer 0.12/0.46 m(최선 설정, 루프 미닫힘) ≫ slam_toolbox 0.5 m+(20° 틀어짐).
   odom_tf만 한 바퀴 끝 오차 0.25 m·3° — SLAM 둘 다 odom보다 나빴음(원인 미확정, 주름 없는 덕트도 같음). raceline.py는 이 지도로 47.4 m, 최대곡률 0.90, 최소벽거리 0.34 m 생성 OK(방 벽 잡점은 '독립 장애물'로 제외됨).
   대안 유지: `slam_mapper.py --backend cartographer`(config/cartographer/limo_race_2d.lua: tracking_frame imu_link 필수, IMU+/odom_race, online correlative off, ceres 가중 100/400, min_score 0.65 — 0.5면 엉뚱한 루프 닫힘)
   / `--backend slam_toolbox`(minimum_travel/time을 줄이면 이동 과소 누적). 실차에서 loop_mapper와 비교.
   테스트: `MAPPER=loop_mapper.py OFF="0 1 0" LX="odom_tf:=false" EXTRA="--own-odom" .sim_tmp/map_lap.sh TAG ""` → maps/real/sim_TAG + 정답 비교 한 줄.
   원래 계획:
   **SLAM 매핑**(3~4 h): 로봇 컨테이너에서 slam_toolbox(1순위)/Cartographer → `export_map.py`로 pgm/yaml + _traj.csv(SLAM 보정 궤적) → raceline.py 그대로.
   트랙 밖 먼 점(사람·가구) 무시 옵션. 시뮬 real 모드에서 먼저 검증.
6. ✅ **(2026-11-05 완료) `scripts/real/localizer.py`**: 파티클 필터 600개, likelihood field(지도 벽 거리변환, σ 0.08, Z_RAND 0.15, 상한 1 m), 빔 60개(scan_valid: 차체·무효 제외, 메시지 각도 그대로),
   움직임 = TF odom→base_link 변화량 + 잡음(이동·회전 3 %), 0.03 m/2°마다 갱신, Neff<N/2 재표집, 출력 TF map→odom(스캔 시각) + /pf/pose, /initialpose로 재초기화. 초기값 = `NAME_traj.csv` 마지막 줄 또는 --init.
   사용: `python3 localizer.py --map maps/real/NAME.yaml --robot limo_pro [--sim] [--a-trans --a-rot]`. 처리 2~3 ms/갱신(노트북).
   **시뮬 덕트 트랙 한 바퀴(Pro, odom_tf 자체 odom), 정답 지도 기준 오차**: PF 0.5 m/s 평균 0.056/95% 0.18 m·옆방향 0.5 cm·방향 최대 6.9°, 1.0 m/s 평균 0.067·옆 0.7 cm.
   비교: odom만 평균 0.34 m·옆 0.27 m / **조교 설정 nav2 AMCL 평균 0.39 m·옆 7 cm** → 자체 PF 채택. loop_mapper 지도로는 world 기준 평균 0.23 m(지도 자체 휨 포함, 옆 0.10).
   교훈: 움직임 잡음 10 %면 U턴(원호 통로: 원 중심 회전은 라이다로 구분 불가)에서 진행방향 0.4 m·11° 흐름 → 3 %. 지도에 없는 점(덕트 틈 너머 방 벽)은 Z_RAND 0.05면 자세를 끌어당김 → 0.15.
   테스트: `.sim_tmp/loc_lap.sh TAG MAP SPEED "LOC CMD"`(OFF=지도 원점 world 자세), `.sim_tmp/world_map.py`(world→정답 지도 maps/real/gt_duct), `.sim_tmp/amcl_run.sh`(조교 AMCL), `.sim_tmp/loc_eval.py`.
   원래 계획:
   **위치추정** `scripts/real/localizer.py`(4~6 h): 파티클 필터(likelihood field), ±90°/±110° 모두, 초기값 = 출발 pose, TF map→odom, 불확실하면 정지 신호.
7. ✅ **(2026-11-05 완료) `race_driver.py --robot limo1|limo_pro [--calib] [--sim] [--vmax V] [--lite]`**: 프로파일로 WB·REAR(=WB/2)·K_MAX(tan(0.9·max_steer_center)/WB)·TRACK,
   명령은 CmdAdapter(Twist ω=v·κ → δ=atan(WB·ω/v) → CmdSender: LIMO1 /cmd_vel, Pro /limo/ack_cmd), 토픽 프로파일, v_meas = odom_speed(Pro 버그 역산)×odom_scale,
   스캔 = scan_valid(0·inf·범위·**자기 차체**), map→odom은 localizer TF(M2O_TAU 0.5, /initialpose 안 보냄), map→odom 1 s 끊기면 정지, ROS_LOCALHOST_ONLY 강제 안 함.
   `--lite`: 정거장 12, 횡후보 0.12 m(27개), 능선 3 → 계획 82→36 ms(노트북), 랩 동일. 프로파일에 vehicle.max_steer_center 0.41, lidar.self_margin 0.07 추가.
   **시뮬 전체 흐름(덕트 트랙, odom_tf + localizer + race_driver, loop_mapper 지도 sim_loop3)**: Pro 1.0 m/s 47.7/47.4/47.4 s 3바퀴 무충돌(덕트 최소 여유 0.22 m, 탈출 0),
   0.5 m/s 94.1 s, LIMO1 1.0 m/s 47.6/47.4 s, --lite 47.6/47.4 s(계획 36 ms). 중간고사 모드(--robot 없음) 회귀 OK(덕트 정답 지도 47.9 s).
   버그 수정 기록: 자기 차체 점(바퀴, 옆 0.165 m)이 장애물 150~1600점으로 잡혀 TIGHT·탈출 반복 → self_margin 0.03→0.07로 obs=0.
   테스트: `.sim_tmp/real_race.sh TAG MAP VMAX RUNSEC [드라이버 인자]`(RB=limo1, OFF, DRVENV="env RACE_DEBUG=1"), `.sim_tmp/duct_clear.py`(GT 덕트 여유).
   원래 계획:
   **race_driver 실차 모드**(4~6 h): `--robot` 프로파일, 출력 Twist/AckermannDrive, 자체 odom(v + IMU 자이로, 드라이버 odom 위치 미사용), 스캔 필터(0·inf·range),
   폭 1 m 트랙 여유 재조정, 지연 보상, 속도 상한 옵션(첫 테스트 0.3), 스캔/위치 끊김 시 정지, Jetson Nano용 lite 모드(CPU 1~2코어 제한으로 계획 시간 측정).
8. ✅ **(2026-11-05 완료)** `docs/practice_next.md`: 전날 준비(USB tar, GitHub fine-grained 토큰 Contents Read-only 7일), 하드웨어, 학교 Wi-Fi→안 되면 핫스팟,
   드라이버(Pro 호스트 / LIMO1 조교 컨테이너), sparse clone + setup.sh, 측정 순서(check_sensors→check_hose 거리별→줄자→calib_speed 바닥·잔디→calib_steer), 결과 calib_로봇번호.yaml, teardown, 문제 대처표.
   매핑·주행 단계는 5~7번 완료 시 추가. 원래 계획:
   **실습 절차서** `docs/practice_next.md`(1~2 h): 시간 배분(셋업 15 / 측정 30 / 매핑 20 / 주행 40 / 정리 15분), 복붙 명령, 문제 대처, 준비물(USB 메모리, 줄자).
   전날 시뮬로 절차서대로 리허설.

다음 실습에서 현장 확인: 호스 점 누락(0.5/1/2/3 m)·바닥 찍힘·이음매 틈, 로봇 인터넷(Docker Hub pull 속도), 수업 Wi-Fi 사용 가능 여부, 노트북 RViz 토픽 수신,
Jetson Nano 계획 시간, LIMO1 실제 라이다 사양(공개 저장소 값과 같은지), control_mode(SWB 위=코드 제어) 값.
기타: `~/limo_pro_src_1104.zip`은 조원 배포용(사용자가 배포 후 삭제 예정). `ref/limo_basic/`(조교 LIMO1 저장소 clone, 194 MB, git 밖).

## 2026-11-18 LIMO Pro 두 번째 실습 (우리 컨테이너 첫 실행)
- 저장소 public 전환(토큰 불필요). 로봇: `git clone --depth 1 --filter=blob:none --sparse ...` → `git sparse-checkout set scripts config docker docs` → `setup.sh limo_pro`.
- **컨테이너를 root로 돌리면 호스트(wego) 드라이버 토픽이 목록만 보이고 데이터 0 Hz** → uid 1000으로 실행하면 10 Hz(UDP 127.0.0.1 설정·기본 설정 둘 다 OK).
  setup.sh가 Pro는 호스트 uid(+HOME=/tmp, docker/robot/bashrc를 /etc/bash.bashrc로 마운트), LIMO1은 root(조교 드라이버 컨테이너가 root라 추정, 미검증). 프롬프트 `(limo_race)`.
- 센서: /scan 10 Hz ±110° 248점(프로파일 일치), /odom 47, /odometry/filtered 30, /imu 101 Hz(편향 0.0001), /limo_status 2 Hz.
  `/limo/ack_cmd`는 처음 `ros2 topic info`에서 Unknown(탐색 지연), 잠시 후 정상. control_mode 0=대기, 1=코드 명령 중. 조종기 없이 코드 명령으로 주행 가능.
- **조교 EKF가 TF odom→base_link 발행**(NaN 아님, 정지 10 s 드리프트 0.1 mm) → 매핑은 `--own-odom` 없이, 주행 때 odom_tf.py 켜지 말 것.
- 보정(`config/robots/calib_pro_1118.yaml`, 로봇 번호 미기록): steer_scale 0.725(좌 0.737/우 0.713), steer_trim −0.0065, speed_scale 0.99, odom_scale 1.0, 지연 0.14 s, 최소 회전반경 약 0.52 m.
  calib_speed 0.3 m/s 장거리는 쏠림으로 라이다 기울기 무효. calib_steer circle은 원 두 개가 나란히 → 가로 4 m × 세로 2.5 m 필요(좁으면 충돌, 옆 충돌 방지 없음).
- 매핑(예시 트랙 = 열린 방 + 가운데 섬, 대회 맵 아직 없음): loop_mapper ICP 인라이어 0.68, 오차 1.7 cm, 보정 0.57 m·1.9°(EKF odom 누적오차 큼). 결과 `maps/real_1118/`.
  raceline이 열린 방에서 직선·각진 꺾임 다각형으로 나옴 + 작은 물체(blob)에 거의 닿음 → 노트북에서 원인 확인 필요. 자율주행은 시간 부족으로 미시도.
- 실수 주의: `scp`는 노트북 셸(`mksung0428@`)에서. 컨테이너에서 치면 `unknown user 1000`.
- 다음 할 일: raceline 열린 공간 처리, calib_steer 옆 충돌 방지·좌우 배율 분리, localizer·race_driver 실차 첫 주행(0.3 m/s), RViz 원격 보기, `teleop_key.py`(미검증) 확인.
  (정정 2026-11-25: 11-18 "각진 다각형"은 png의 파란 선 = 추출 루프. 실제 레이스라인(빨강)은 매끄러웠고, 물체는 사람이었음)

## 2026-11-25 LIMO Pro 세 번째 실습 — 실차 첫 자율주행 성공
- 망: 학교 KT_GiGA_1D78(172.30.1.x, 로봇 .121, 노트북 동글 .68). 노트북이 iptime_ring으로 혼자 넘어가고 로봇 Wi-Fi가 15 s+ 끊겨 SSH가 자주 끊김
  → SSH 창이 닫혀도 컨테이너 안 프로그램은 살아 있다(옛 race_driver가 go를 받아 혼자 주행함). 재접속 시 `pgrep -af "race_driver|localizer"` 먼저, 비상정지는 조종기 SWB 가운데.
  다음엔 로봇 호스트 tmux(설치 여부 미확인) 또는 nohup으로 실행 검토.
- 보정은 calib_pro_1118 재사용(실습용 Pro 1대). EKF TF odom→base_link 있음 → --own-odom/odom_tf 안 씀.
- 매핑(loop_mapper): t1125 인라이어 0.89·오차 1.8 cm·보정 3 cm/0.6°, t1125b도 정상(독립 장애물 119개 = 사람·물건). 지도 사본 `maps/real_1125/`(커밋).
  **두 지도 모두 raceline 루프 추출 실패**: 출발 pose(매핑 끝 자세)가 섬 끝 바로 옆이라 출발점 수직선이 섬을 못 맞혀 트랙이 안 잘림 → Hybrid A* 폴백으로 생성(13.4 m, 최대곡률 2.0).
  매핑은 섬 옆 직선 구간 가운데서 끝낼 것. 코드 보완 필요(수직선이 내벽 못 맞히면 출발점을 앞으로 옮겨 재시도).
- **localizer 버그 수정(81deb17)**: 스캔 시각 TF가 EKF(30 Hz) 지연으로 없으면 스캔을 버려 map→odom이 첫 1회만 발행 → 드라이버가 pose 없음으로 무음 정지(READY는 30 s 후 그냥 뜸).
  최신 TF가 0.2 s 이내면 사용. go.py는 연결 직후 유실 → 0.3 s 반복 발행.
- 주행: `--vmax 0.3`, 이어서 0.5로 레이스라인대로 완주(랩타임·plan ms 기록 못 함). 사람이 장애물 흉내로 끼어들자 이상한 방향으로 가서 벽 충돌(로그 없음).
  손으로 옮긴 뒤엔 localizer가 옛 위치 유지 → localizer 재시작 필요(또는 /initialpose).
- RViz 원격(ef3377b, ea437d6): `scripts/real/viz_relay.py`(컨테이너에서 `python3 viz_relay.py > /tmp/relay.log 2>&1 &`) = 도메인 0 localhost 토픽을 도메인 42 Wi-Fi로 재발행(/scan 5 Hz best effort, tf_static 병합).
  노트북: 컨테이너에서 `ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=42 rviz2 -d config/rviz/real.rviz`. 로봇 쪽 송출 확인(/tf 50 Hz, /scan 3.4 Hz), **노트북 RViz 표시는 미확인**.
  /scan은 best effort라 reliable 구독이면 0개. 컨테이너 HOME=/tmp라 `~` 대신 절대경로.
- 다음 할 일: 노트북 RViz 표시 확인, loop_mapper 매핑 중 /map 발행, raceline 출발점 보완, 속도 0.5→1.0 + 랩·plan ms 기록, 움직이는 사람/정지 장애물 회피 로그 확인, tmux/nohup 실행, 손으로 옮긴 뒤 재위치 절차.

## 2026-11-25 ROS2 명령 버전 (limo_race 패키지) — python3 버전과 별개로 추가
- 이유: 조교 지적 "ROS 수업인데 python 파일 하나로 통합해 python3 로 실행". python3 버전은 그대로 유지, 둘 다 사용 가능. 명령 정리 `docs/ros2_commands.md`.
- 패키지: `src/limo_race`(ament_python, 기존 scripts 모듈을 import 해 재사용 — 알고리즘 코드 복제 없음), `src/limo_race_msgs`(RacePlan, ControlEvent).
  빌드: `colcon build --symlink-install --base-paths src/limo_race src/limo_race_msgs`(setup.sh 가 컨테이너에서 자동, ARM64 이미지에서 1분 확인). sparse-checkout 에 `src/limo_race src/limo_race_msgs` 추가.
- 노드: mapper(/map 1 Hz 실시간 + /mapping/trajectory, 서비스 /mapper/finalize) → map_saver(서비스 /map_saver/save → 파일) → map_server(/map, /map_traj)
  → raceline_generator(/map → csv + /race/raceline) / global_path(csv → /race/raceline) → localizer → local_planner(/race/plan, /race/local_path) → controller(모터 명령).
  파라미터는 ROS 파라미터(`--ros-args -p`), launch 는 `robot:= map:= vmax:=`, calib 기본 auto(그 로봇 최근 calib_*.yaml, `calib:=none` 끔).
  노드끼리는 지도·경로를 토픽(transient local)으로 받는다(내부에서 임시 pgm/yaml 로 바꿔 기존 클래스에 넣음, 왕복 바이트 동일 확인).
- 단계별: `ros2 launch limo_race mapping.launch.py robot:=limo_pro map:=NAME` → `ros2 service call /map_saver/save std_srvs/srv/Trigger`(Ctrl+C 는 저장 안 함)
  → `ros2 launch limo_race raceline.launch.py map:=NAME` → `ros2 launch limo_race race.launch.py robot:=limo_pro map:=NAME vmax:=0.5` → `ros2 run limo_race go`.
  통합본: `ros2 run limo_race bringup robot:=limo_pro map:=NAME`(첫 Ctrl+C = 매핑 끝·저장·레이스라인·주행 준비, 다음 Ctrl+C = 정지·종료. launch 는 Ctrl+C 에 전부 꺼져서 run 노드가 단계별로 launch 를 띄움).
- 막힘 대처 분리: controller 가 /race/control_event(STUCK / MANEUVER_DONE / MANEUVER_STALLED) → local_planner 가 가상 장애물·Hybrid A*(RacePlan MANEUVER)·조향 후진(REVERSE) 결정.
  controller 는 STUCK 알린 뒤 응답까지 정지(최대 5 s). 계획 타이머와 이벤트 처리는 같은 콜백 그룹(섞이지 않게).
- 루프 보정 생략(짧음/출발점에서 멂/ICP 신뢰 낮음)이면 저장은 하되 매핑을 멈추지 않는다 → 출발점 근처에서 다시 저장하면 덮어씀(bringup 은 Ctrl+C 재저장, 3초 안 두 번 = 그 지도로 진행).
- 시뮬 검증(덕트 트랙, Pro, 자체 odom, calib none): 같은 지도 ros2 47.8/47.3/47.4 s vs python3 48.2/47.4/47.4 s(덕트 여유 0.199/0.203), 박스 2개 world 48.2/48.0/47.9 vs 48.1/47.9/47.9(박스 여유 0.236/0.200),
  plan 중앙값 77/82 ms(박스 142/143). STUCK·STALLED 주입 → 가상 장애물·Hybrid A*·후진·완료 보고 정상. bringup 전체 흐름 2바퀴 47.8/47.4 s, 남는 프로세스 없음.
- 고친 문제: TF 전용 스레드가 rclpy 종료 후에도 대기 → launch 가 SIGTERM(stop_tf 로 명시 종료). go 가 구독자 1개(planner)만 보고 보내 controller 가 못 받음 → 2개 대기.
  odom_tf 는 시작 2초 정지 상태로 자이로 편향 측정 → `go:=true` 즉시 출발 금지(편향 0.045 rad/s 로 잘못 재서 위치 2.7 m 틀어짐).
  백그라운드 셸에서 띄운 프로세스는 SIGINT 가 무시 상태로 상속됨(시험 스크립트 주의, controller 는 직접 신호 처리 등록).
- 시험: `.sim_tmp/r2_full.sh TAG RUNSEC [VMAX]`(SKIPMAP=1, M=지도, WORLD, BOXES, INJECT=1 ITYPE IVAL), `.sim_tmp/r2_bringup.sh`, `.sim_tmp/r2_warn.sh`, `.sim_tmp/r2_offline.sh`, `.sim_tmp/duct_obs.world`(박스 2개)+`box_clear.py`.
- 실차 미검증: 노트북 RViz 표시(viz_relay 에 /mapping/trajectory, /race/car_pose 추가), Jetson 에서 노드 분리 후 계획·제어 지연.

## 2026-12-02 LIMO Pro 네 번째 실습 — ROS2 버전 실차 첫 주행, 1.0 m/s 13.3 s/랩
- 망: 학교 KT_GiGA_1D78에서 로봇 Wi-Fi가 또 끊김(공유기까지는 정상, 로봇만 100 % 손실) → **핫스팟(로봇 172.20.10.11, 노트북 .8)이 안정적**(손실 0, 약 60~100 ms). 다음에도 핫스팟부터.
  핫스팟 scp는 여전히 느림(pgm 170 KB가 0 %에서 멈춤) → 지도 파일은 로봇 화면에서 확인, 노트북 사본 없음(maps/real_1202 비어 있음).
- **조교 `wego/teleop_launch.py`가 범용 `limo_base`(limo_driver.cpp)를 띄우도록 바뀜** → 이 드라이버의 publishOdometry에 Ackermann 분기가 없어 Ackermann 모드에서
  "Invalid motion mode" 50 Hz 반복 + **/odom 미발행**. 해결 = `scripts/real/pro_driver.launch.py`(URDF + limo_base_ackerman + ydlidar + EKF, 카메라 제외)를 호스트에서 실행:
  `ros2 launch ~/Documents/drv/pro_driver.launch.py`(오늘은 heredoc으로 ~/Documents/drv 에 만듦, 커밋 4d37c8c — push는 사용자가 해야 함. 권한 검사가 push 막음).
  시작 직후 "Invalid motion mode" 4줄은 정상. docker pull 중 모터보드 "Check sum failed" 몇 줄은 무해.
- 셋업: docker pull이 압축 해제 중 멈춤(부하 0) → Ctrl+C 후 setup.sh 재실행으로 완료, 빌드 15 s. 셋업까지 약 40분 → 예선 4분 기준 너무 느림, 이미지 사전 준비 필요.
- check_sensors: /scan 10, /odom 49.9, /odometry/filtered 30, /imu 100 Hz, motion_mode 1, control_mode 3(조종기), 배터리 11.3 V.
- 매핑 t1202(ROS2 mapping.launch): ICP 인라이어 0.76, 1.7 cm, 보정 0.21 m·1.85°, 382×449칸. raceline: 최단선 5.36 m(이상), QP 실패 → 중앙 루프 폴백 → 12.37 m, 곡률 1.76(한도 1.25 초과), 벽 0.43 m, 독립 장애물 173개.
- 주행(ROS2 race.launch, calib_pro_1118): 0.3 m/s + 장애물 회피 성공. **vmax 1.0: 13바퀴 이상 완주, LAP 13 = 13.33 s.**
  상태 줄 문제: **plan 330~456 ms**(노트북 80 ms의 5배), **장애물 없는데 obs 1200~2500점**, o +0.3~0.5 m 계속 치우침, clr 0.12~0.19, localizer 점수 0.62~0.75,
  "회피 방향 결정 ... 장애물 −1.9 m"(트랙 밖 물체로 추정). 열린 방 트랙이라 사람·물건이 장애물로 대량 인식 → 계획 느려짐·치우침.
- **사용자 관찰: 갑자기 들어온 사람/장애물을 약 2초 늦게 피함.** 원인 후보: ① 스캔 시각 TF를 0.05 s 안에 못 찾으면 장애물 인식에서 스캔을 버림(race_driver on_scan, localizer와 같은 문제 가능)
  — 측정용 `scripts/real/check_scan_tf.py` 만듦(실차 미실행) ② plan 400 ms(확인됨) ③ obs 수천 점(확인됨) + 3점 이웃 조건·W_HYST.
- **race.launch를 Ctrl+C로 끌 수 없었음**(원인 미확인, docker exec 셸). 정지는 조종기 SWB 가운데 + 다른 창 `pkill -f "limo_race/lib"`.
- 다음 할 일: (1) Ctrl+C 종료 문제 (2) 장애물 지연: check_scan_tf 실측, TF 폴백, obs 점 줄이기(트랙 밖 점 제외 — 지도 빈칸·트랙 내부만), Jetson plan 시간(lite, 점 수 상한)
  (3) raceline 곡률 초과·최단선 이상 원인 (4) 실차 후진/Hybrid A* 첫 검증(통로 막고 0.3 m/s) (5) 추월(움직이는 물체 추적, 예상 20~30 h) — 지연 수정 후
  (6) 셋업 시간 단축(드라이버 launch를 setup 안내에 반영, teleop_launch 안내 문구 수정).
- **12-02 주행 영상 분석**(사용자 촬영 3개, ~/Downloads/IMG_6963.mov 등, 소리 없음): 트랙 = 넓은 방 바닥에 **덕트 1개(약 5 m)를 섬으로** 두고 양 끝을 도는 타원 루프.
  바깥 경계 없음(방 벽·앉은 사람·다른 팀 LIMO·검은 케이스·의자) → obs 수천 점·레이스라인 이상의 원인과 일치. 다른 팀 LIMO가 같은 공간에서 동시에 움직임.
  우리 차(번호 02)는 앞에 **파란 범퍼(차체보다 넓고 앞으로 수 cm 튀어나옴)**가 달려 있음 → 프로파일 차체(0.322×0.220, 추정)에 범퍼 미반영.
  사람 다리·케이스 사이는 통과. **흰색 가는 의자 다리(지름 약 2 cm)에 범퍼가 걸려 약 7초간 갇힘 → 사람이 들어서 뺌**(IMG_6963 13~21 s). 후진 탈출이 보이지 않음.
  추정 원인: ① 가는 다리는 1 m에서 라이다 점 1~2개(0.89° 간격 = 1.55 cm) → "0.15 m 안 이웃 3개" 잡음 필터가 지움 → 약 0.5 m까지 와야 보임
  ② 붙은 물체는 scan_valid 차체 마스크(base_link 기준 앞 0.231 m·옆 0.18 m 안, self_margin 0.07) 안이라 안 보임 → 같은 전진 반복 ③ 실차 STUCK→후진 미검증.
  할 일: 차체·범퍼 실측해 프로파일 반영(마스크는 실제 몸체 크기로 좁히고 margin 최소화), 거리별 이웃 기준(먼 점은 1~2점도 허용, 연속 스캔 누적으로 잡음 판정), 실차 후진 검증.

## 2026-12-03 dev 브랜치 (성공 버전 = main/태그 ok-1202 보존)
- 변경(4bcde27, 실차 모드만): set_body(프로파일 길이·폭 + bumper_front 0.07/bumper_side 0.005 → 원 5개 −0.122~+0.192, r 0.1215, C_HARD 0.154/C_TIGHT 0.131/C_START 0.109),
  scan_valid 범퍼 구간 마스크(옆 여유 0.07 → 범퍼옆 +0.01, 범퍼 앞면 바깥은 전부 살림; self_margin_front), 가는 물체(이웃 <3이어도 직전 스캔 6 cm 이내 점 있으면 인정),
  레이스라인 2.1 m 밖 점 제외, 스캔 TF 폴백 0.1 s, Pro planner.lite: true + race.launch lite:=auto(끄려면 lite:=false, python3 --no-lite). raceline.py 차체는 그대로.
- 시뮬 비교(덕트 + 박스 2 + 2 cm 기둥 3, `.sim_tmp/duct_thin.world`, 1.0 m/s, 범퍼 포함 여유 `BUMPER=0.07 box_clear`):
  | 버전 | 랩 | 기둥·박스 여유 | 덕트 여유 | plan | 탈출 |
  | ok-1202 | 63.9/62.5 | **0.000(접촉)** | 0.112 | 72 | 10 |
  | dev lite | 48.5/48.2/48.2 | 0.160 | 0.116 | 37 | 0 |
  | dev lite 끔 | 48.9/47.8/48.2 | 0.199 | 0.077 | 75 | 0 |
  | dev lite, 느린 CPU | 49.0/48.4/48.4 | 0.158 | 0.053 | 96(p90 344) | 0 |
  | dev lite 끔, 느린 CPU | 49.3/57.8(2바퀴) | 0.191 | **−0.069 덕트 충돌** | 350(p90 628) | 3 |
  느린 CPU = local_planner 를 코어 1개 + 같은 코어 부하 2개(`.sim_tmp/r2_full_slow.sh`, SLOWCPU=1) → lite 끔 plan 350 ms 로 12-02 실차(330~456)와 비슷하게 재현.
  **결론: lite 켬 유지**(느린 CPU에서 lite 끔은 덕트 충돌·탈출). 실차에서 plan ms·랩 재확인 예정.
- 이미지 v2(2026-12-03, dev setup.sh 기본): slam_toolbox 제거 + tf2_ros_py 명시 → 압축 해제 2.63 → 1.48 GB, 받기/tar 562 → **347 MB**. Docker Hub `tjdalsrb0428/limo-robot:v2` push, USB용 `/home/mksung0428/limo-robot_v2.tar`.
  ARM64 에뮬레이션에서 numpy/scipy/skimage, ackermann·limo_msgs, limo_race 빌드(44 s)·import·실행 파일 17개 확인. v1은 Hub에 남김(문제 시 `setup.sh limo_pro --image tjdalsrb0428/limo-robot:v1`).
  slam_mapper.py·config/slam·config/cartographer/limo_race_2d.lua 삭제(매핑은 loop_mapper만). 카메라는 쓰지 않음(라이다 + odom/IMU만).

## 2026-12-07 명령 한 줄(dev) + 로봇 무관 개선(dev-run)
- 브랜치: main(=ok-1202 성공 버전) ← **dev**(12-03 개선 + Enter 진행 + run.sh) ← **dev-run**(dev + 아래 개선). 다음 실습: dev 먼저, 이어서 dev-run. 절차서 `docs/practice_next.md`.
- 기말 조건(사용자 전달): 방법 제한 없음(launch·sh·alias 무엇이든), **대회장에서 새로 매핑한 지도로 주행**, **어떤 Pro 를 받을지 모름** → 특정 지도·로봇에 맞춘 튜닝 금지.
- **명령 한 줄**(dev): setup.sh 가 `~/Documents/race`(= scripts/real/run.sh) 생성. `~/Documents/race`(Q1 매핑부터) / `race skip`(저장 지도) / `race off`(전부 끔).
  인자: skip, 지도 이름(기본 t1), 속도(기본 1.0), viz, `키:=값`(bringup 인자, 예 lite:=false, learn:=false, skip_raceline:=false).
  run.sh: 컨테이너 확인(꺼져 있으면 start) → 드라이버(pro_driver.launch, setsid nohup, 로그 .run/driver.log) → wait_topics.py(/scan·/odom) → 컨테이너에서 bringup(docker exec -d) → 로그 tail + 키 전달(FIFO .run/ctl).
  **SSH 끊겨도 드라이버·주행 계속**, 다시 run.sh 치면 이어 붙음. 시뮬 시험용 env: LIMO_CONTAINER, SUDO=, NO_DRIVER=1, LIMO_ENV.
- **bringup 키**(dev): Enter = 다음(매핑 끝 저장 / READY 뒤 출발), y = 저장 경고 무시하고 진행, r = 재위치(/initialpose = _traj.csv 마지막 자세), Ctrl+C·q = 정지·종료(남은 limo_race 노드 SIGKILL 정리).
  화면 전체를 `maps/real/logs/지도_MMDD_HHMMSS.log` 로 저장. 시뮬: Ctrl+C 2~3 s 에 완전 종료.
- dev-run 추가:
  1. **raceline 출발선 보완**: 출발선이 섬을 못 맞혀 방이 둘로 갈리면 매핑 궤적을 따라 후보(궤적과 1회 교차·양쪽 벽) 재시도. 최단선 QP 곡률 실패 시 중앙 루프 주변 refine.
     11-25 t1125 추출 실패 → 12.12 m 곡률 1.28, t1125b 13.42 m 곡률 2.00 → 12.23 m 1.28. 시뮬 지도 결과 동일.
  2. **조향 자동 보정**(robot_profile.SteerLearner, 기본 켬, learn:=false / --no-learn): IMU ω·바퀴 v로 실제 조향 atan(L·ω/v) vs 0.15 s 앞 명령 → RLS(0.997)로 실제 = k·명령 + b,
     0.5 s 마다 배율 ±0.01·0점 ±0.002 씩 적용(한 번에 바꾸면 커브에서 출렁여 덕트 여유 0.08). 시뮬 '다른 로봇'(sim_pro_ack env SIM_STEER_GAIN=0.75 SIM_STEER_OFFSET=0.03):
     끔 48.2/48.1/47.9 s |o| 0.08/0.15 → 켬 48.6/47.4/47.4 s |o| 0.04/0.10. 0점은 실제(+0.027)의 절반 정도만 잡음(시뮬 미끄럼 비선형 추정), 추적은 개선.
  3. **위치 불확실 경고**(경고만): localizer 점수<0.45·퍼짐>0.25 m 2 s / 주행 노드는 진행 방향이 레이스라인과 반대 1.5 s 또는 1.2 m 이탈 2 s
     (좁은 통로에선 180° 뒤집힌 자세도 점수 0.5~0.8 → 점수만으론 못 잡음). 납치 시험 1.9 s 뒤 경고, 정상 주행 오경고 0.
  4. 레이스라인 벽 여유·곡률 한도: 덕트 트랙 길이 차 <0.3%, 실차 지도는 1~3% 들쭉날쭉 → **기본값(0.30, 1.25) 유지**.
- 최종 회귀(dev-run, 다른 로봇): run.sh 전체 흐름 48.2/47.5/47.3 s 무접촉, 장애물(박스+가는 기둥) 49.1/48.5/48.3 s 박스 여유 0.184(범퍼 포함) 무접촉·탈출 0.
- 시험 도구: `.sim_tmp/run_test.sh TAG RUNSEC`(run.sh 전체 흐름, SKIP=1, SIMENV, WORLD), `run_test2.sh`(r 재위치 + 납치 경고), `learn_cmp.sh`(LS, SIMENV, M), r2_full.sh SIMENV 지원.
- 이미지 크기: 받기 347 MB(압축) → 로봇에서 1.48 GB 로 풀어 씀. USB tar(docker save)도 347 MB 압축 → load 도 풀기 시간은 같다(받기만 절약). 다음 실습에서 시간 측정.

## 2026-12-09 기말 최종 공지 → 제공 지도 방식 (exam 브랜치, dev-run 에서 분기)
- 공지 요점: 12/16 13~14시 조교 점검, 경기 = LIMO PRO 본체 화면 + 무선 키보드·마우스만, **Wi-Fi 끔(외부 연산·AI·원격 금지)**,
  **지도(pgm/yaml) 제공·매핑 없음(전날 공유)**, 상대가 출발 위치 결정, 키보드 출발 필수, E-stop = 조종기(SWB),
  5랩 먼저 또는 2회 추월 승, 장애물 2개(학생 1 + 심판 1), 충돌·후방추돌 페널티(1랩 추가), 5초 넘게 갇히면 E-stop 허용, 재시작 시 initial guess 허용.
  트랙은 덕트로 막힌 형태, 폭 약 1.2 m(사용자). 차는 주행 방향으로 놓는다 → 출발 = 놓인 방향.
- **경로는 LIMO 안에서 생성**(노트북에서 만든 경로 = "외부 기기 생성 경로" 위험). 노트북은 전날 같은 코드로 결과 미리보기만.
- 시험 명령: `~/Documents/race given 지도.yaml` → 지도를 maps/real/이름 으로 복사(궤적·레이스라인 지움) → LIMO 에서 레이스라인 →
  자동 위치 찾기 → `[위치] 확정` + READY → Enter 출발. SWB 가운데 = 일시정지·재위치, 위 = 재출발(엔터 없음). 절차서 `docs/practice_exam.md`.
- A. raceline.py: 출발 pose·궤적 없으면 자동 출발선(트랙 능선 점마다 24방향 중 가장 짧게 양쪽 벽에 닿는 수직선), 후보 루프 5개 중
  가장 많이 나온 고리(트랙 밖 통로 섞이면 경고 — 정답 지도는 덕트 바깥 바닥까지 빈칸이라 63.7 m 바깥 고리가 섞였음).
  주행 노드: 출발 전 계획 스레드가 레이스라인 0번 = 차에서 가장 가까운 점, 진행 방향 = 차 방향(반대면 뒤집음), ROS2 는 /race/line_aligned 로 controller 에 전달.
  막힌 덕트 트랙은 출발 위치 무관하게 같은 선(45.9/47.4 m), 열린 방(t1125b·track1)은 궤적 없이 불안정(8곳 중 1곳 실패, 곡률 초과) → 연습 때만 궤적 레이스라인 사용.
- B. `scripts/real/global_loc.py` + localizer 탐색 모드(--init·_traj.csv 없으면 자동): 출발 신호 전까지 정지 스캔 5장으로 1초마다 탐색.
  후보 = 레이스라인 옆 ±0.5 m·접선 ±30°(정/역) → 거친 점수(σ 0.15, 0.1 m·4°) 상위 50 → 2단계 정밀화(빔 120) → 5장 평균,
  빔 경로 빈칸 검사(벽 뚫는 자세 감점), 벽 표면 기준 거리장(덕트를 꽉 찬 원통으로 그린 지도에서 틀린 자세 1등 하던 문제).
  판정: 1등 ≥0.45, 트랙 기준 1.5 m 넘게 다른 곳·방향 30° 이상 2등과 차 ≥0.02. 원호 통로 원중심 회전·직선 앞뒤 0.3~0.6 m 는 라이다로 구분 불가지만 트랙 기준 같은 자세라 허용.
  시뮬 덕트 트랙은 점대칭이라 반대편(23.5 m)이 0.03 차 2등 → 스캔 1장은 애매, 5장 평균으로 해결.
  오프라인(가짜 스캔, 잡점 10 %) 두 지도 80회 잘못 확정 0. 코어 1개 1.3 s(Jetson 추정 3~4 s). 후보 20 이면 잘못 확정 생김 → 50 유지.
  정지 중 흔들림 무시(0.15 m/5° 넘게 바뀔 때만 재초기화), 탐색 회차 번호로 늦게 끝난 결과 무시(출발 직전 결과가 재위치 때 적용되던 버그).
- E. 주행 노드: /limo_status control_mode ∈ MANUAL_MODES(3, 11-18·12-02 실측 가정) = 일시정지 → 막힘·탈출·가상 장애물 지우고 /race/relocalize
  (localizer 반경 1 m 전방향 재탐색), SWB 올리면 재출발. /race/loc_ok(localizer) 가 False 면 확정까지 대기. control_mode 바뀔 때마다 `[상태]` 로그.
  **실차에서 SWB 가운데 값이 3인지 반드시 확인**(다르면 race_driver.py MANUAL_MODES 수정).
- D. run.sh: `given 지도.yaml`(지도 옆 이름_raceline.csv 있으면 사용 = 연습용), `export 이름`(매핑 지도 → maps/given/이름g.* 궤적 빼고).
- 시뮬 결과(덕트 트랙, Pro, 자체 odom, 모두 무접촉·탈출 0): 출발 2곳 × 정/역 46.8~47.8 s, 자동 찾기 2 s, 순간이동(들어 옮김) 뒤 4 s 재확정,
  SWB 정지 → 방향 40° 돌려 놓기 → 1.2~1.3 s 재확정 → 재출발(python3·ROS2 둘 다), run.sh given(0.05 m 정답 지도, 역방향) 명령~READY 6 s 47.0/46.3 s,
  export → given 0.9 s 확정 48.1/47.7 s.
- 시험 도구: `.sim_tmp/align_test.sh`, `gl_test.sh`(순간이동 = `gz model -m limo -x -y -Y`), `estop_test.sh`·`e2_test.sh`(status_pub.py 가짜 SWB, gt_pose.py),
  `d_test.sh TAG RUNSEC "x y yaw" GIVEN_YAML`, `gl/offline.py MAP N --line --prior`(NS=5 장 평균), `notraj/to05.py`(0.05 m trinary 변환), `given/exam_gt.yaml`.
- 셋업: `bash /media/wego/MINGYU/go.sh exam` (go.sh·이미지 v2 변경 없음 → USB 갱신 불필요). 로봇에서 받기 전 저장소 public 필요(평소 private).
- 조교 질문 목록(미확인): 지도 받는 시점·방법·해상도·도구, 출발 위치(정해진 칸 여부), 첫 출발 전 initial guess 허용, 경기 전 프로그램 미리 실행 허용.

## 2026-12-10 여러 모양 트랙 시험 (exam 브랜치)
- 트랙 생성 `.sim_tmp/tracks/gen.py NAME`(oval/curvy/hairpin/complex, 덕트 폭 1.2 m(complex 시케인 1.0), 직선·원호 명령 + 자동 닫힘,
  장애물 0.3 m 박스 2개 `NAME_obs.world`, 출발 3곳 `NAME_starts.txt`), 제공 지도 `given_in/NAMEi.yaml`(0.05 m, 덕트 바깥 미관측 = 실제 조교 지도 추정),
  `given/NAMEg.yaml`(바깥까지 빈칸). 시험 `trk_test.sh TRACK START OBS LAPS`(run.sh given 흐름, 결과 `results.txt`).
- 수정 1(59b800b, push): 자동 출발선 고리 선택 다수결 → **통로가 가장 좁은 고리**. 바깥까지 빈칸인 지도에서 타원이 덕트 바깥 고리(통로 반폭 1.1)를 고르던 문제.
- 수정 2(f633e80): 정지 스캔으로 구분 안 되는 자세(반원 U턴 원호 위 어디든, 비슷한 헤어핀 입구가 늘어선 직선)에서 '애매'로 출발 불가
  → 후보 최대 20곳에 파티클을 나눠 출발 가능, 달리며 가려냄(0.4 m/20° 넘게 튀면 /race/loc_jump → 주행 노드가 레이스라인 위치·방향 다시 맞춤).
- 결과(Pro, 1.0 m/s, 2바퀴, 모두 무접촉·탈출 0): 타원 34.4~36.8 s, 커브 50.4~53.6 s, 헤어핀 60.6~64.0 s, 복잡 63.5~65.5 s,
  덕트 최소 여유 0.08~0.16 m, 박스 0.20~0.23 m(범퍼 포함). 커브 U턴 출발: 후보 16곳 → 5번 바뀐 뒤 확정. 헤어핀 직선 출발: 9곳 → 2번 바뀐 뒤 확정.
  회귀: 기존 덕트 제공 지도 역방향 47.0/46.3 s, SWB 정지·40° 돌림·재출발 정상(재출발 직후 덕트 여유 0.05 m, 이전 0.15).
- 주의: 레이스라인 생성이 복잡 트랙에서 노트북 34 s(Jetson 은 더 김) → 명령~READY 46~55 s. 헤어핀·복잡은 레이스라인 곡률 1.38~1.40(한도 1.25 초과, 주행은 정상).
  후보 여러 곳으로 출발하면 처음 몇 m 동안 위치가 튈 수 있다(시뮬에선 무접촉).

## 2026-12-12 LIMO Pro 다섯 번째 실습 (로봇 키보드만, USB 없이 clone + docker pull)
- 로봇 시계가 틀려 git clone 인증서 오류 → `sudo date -s`. 이전 조가 로그인 환경에 `ROS_DOMAIN_ID=6`·없는 alias 파일을 남겨 드라이버 토픽과 도메인이 어긋남,
  `/dev/ttylimo` 없음 → /odom·/limo_status 미발행. ros2 daemon broken pipe → `ros2 daemon stop/start`. root 가 만든 파일은 `sudo rm`.
- 해결 후 exam 매핑 p3(레이스라인 15.7 m), 1.0 m/s 는 통로 약 60 cm 라 커브 바깥 덕트 접촉(사용자: 시험 통로 1.2 m 이므로 무시).

## 2026-12-13 시험 대비 정리 (exam 브랜치)
- **준비 한 줄**: `curl -skL https://raw.githubusercontent.com/tjdalsrb0428-cloud/limo-roboracer/exam/scripts/real/go.sh | bash`
  = 시계 맞춤 → 옛 컨테이너·드라이버·데몬 정리 → 도메인 0·LOCALHOST_ONLY 1 고정(로그인 환경 무시) → sparse clone → 이미지(받기 90 s 멈추면 재시도)
  → setup.sh → `maps/given/*.yaml` 마다 레이스라인 미리 생성(`race prep`). 경기: `~/Documents/race given 지도이름` → READY → Enter.
- run.sh: `given`/`map 이름`(매핑→Enter 저장→레이스라인→`maps/given/이름g` 내보내기)/`prep`/`drv`/`log`/`off`. 드라이버 = `pro_driver.launch.py`
  (모터 포트 ttylimo 없으면 ttyTHS1, 라이다 /dev/ydlidar 없으면 ttyUSB*), `wait_topics.py` 점검 줄 `[점검] /scan … /odom … TF … /limo_status …`.
  제공 지도는 `norm_map.py`(map_server 규칙: trinary/scale/raw·negate·16비트·png·각도 → 표준 P5, 30 cm 미만 고립 잡점 제거), 해시가 같으면 레이스라인 재사용.
  끝나면 `log_summary.py` 주행 요약. bringup: READY 전 Enter = 출발 예약, `/race/loc_ok` 확정 전에는 출발 안 함. 컨테이너 프롬프트 `(mingyu)`.
- localizer: 확정 뒤 차를 옮기면(odom 5 cm/5° 또는 확정 때 스캔과 빔 40 %가 0.15 m 넘게 다름 2장) 확정 해제·재탐색. `drop_foreground`(60 cm 미만·배경보다 앞에 뜬 덩어리)를
  위치 찾기와 주행 중 PF 갱신 양쪽에서 제외(옆 상자·앞 상자 출발 시 엉뚱한 확정 해결). 5장 평균은 상위 50 후보 전부 재평가.
- **위치 판정 보완(12-13)**: 확정 기준은 그대로(1등 ≥0.45, 2등과 차 ≥0.02). 확정 못 하면 1등−0.12 이내 후보(이전 0.05)로 출발 가능,
  1등이 0.30~0.45 여도 후보 출발 가능(이전엔 READY 영영 안 뜸). 출발 전 여러 후보일 때 발행 자세를 1등 후보로 고정
  (정지 중 미세 odom 흔들림으로 후보 사이를 오가면 주행 노드가 레이스라인을 계속 다시 맞춰 READY 가 안 뜨던 간헐 버그).
  확정 차를 0.05 로 올리는 안은 틀린 확정을 줄였지만 긴 직선에서 후보 20곳 출발 → 옆·앞 상자 있을 때 틀린 후보로 바뀌어 덕트 충돌 → 폐기.
- 실제 연습 지도형(0.05 m, 8.7×6.3 m 고리 트랙) 오프라인 40곳: 지도=현장이면 40/40 정답. 현장을 일부러 다르게(벽 두께·틈·사람, 1.5~3 % 휨) 하면
  직사각형 고리라 반대편·반대 방향 자세를 틀리게 확정하는 경우 40곳 중 최대 3곳 — 남은 위험, **실차 랜덤 위치 10곳으로 확인할 것**. 레이스라인 17.6 m(노트북 37 s).
  도구: `.sim_tmp/gl/offline3.py MAP N --line --prior`(env NS=5, SCANMAP=현장 지도, WARP, ROT, G_상수=값), `gl/cmp.sh`.
- 시뮬 회귀(수정 후, Pro 1.0 m/s, 모두 무접촉·탈출 0): 헤어핀 3곳 62.2~62.5, 커브 53.2, 복잡 64.2, 타원 35.4, 덕트 47.5, 덕트+옆·앞 상자 47.7 s.
  덕트 반대편+상자: 점대칭 트랙이라 대칭 위치로 확정됐지만 경로 모양이 같아 무접촉 주행(랩 계수만 어긋남).
  SWB 90°(덕트를 정면으로 보게 돌림)·180°(반대 방향): 위치는 0.7 s 에 정확히 재확정, 재출발 후 회전반경 때문에 덕트 접촉 → 탈출 후 완주(66~67 s).
  → **돌려 놓을 때는 통로와 나란히, 원래 주행 방향으로**(레이스라인 방향은 처음 출발 방향 유지 = 역주행 방지).

## 2026-12-13 마지막 실습 — 제공 지도 방식 실차 성공 (exam 66b9308)
- 순서(로봇 키보드, 터미널 1 = 주행, 터미널 2 = RViz):
  1. `curl -skL https://raw.githubusercontent.com/tjdalsrb0428-cloud/limo-roboracer/exam/scripts/real/go.sh | bash` (sudo wego)
  2. `~/Documents/race map p1` → 조종기(SWB 가운데) 한 바퀴 → 출발점 근처 정지 → Enter → `[run] 제공 지도 흉내 … p1g.yaml` 뜨고 프롬프트 복귀 = 끝
  3. 매핑 끝 자리와 다른 곳에 달릴 방향으로 놓고 `~/Documents/race given p1g fresh` (fresh = pgm/yaml 만으로 레이스라인 새로 생성 = 시험 조건, Jetson 에서 `[QP]` 줄 반복 1~3분)
  4. 터미널 2 `~/Documents/race rviz` → 라이다 점이 벽과 겹치는지 확인(틀리면 2D Pose Estimate) → RViz 닫기
  5. 터미널 1 에 READY → SWB 위 → 터미널 1 에서 Enter → 출발 성공. 끝은 Ctrl+C(요약).
- 다시 실행하면 `드라이버 이미 켜져 있음` 은 정상. fresh 없이 `race given p1g` 면 레이스라인 재사용(바로 READY).
- `race rviz` 추가(66b9308): 로봇 호스트 rviz2 + config/rviz/real.rviz, 도메인 0·localhost 고정. 2D Pose 는 자동 찾기 중이든 확정 뒤든 항상 우선(차를 옮기면 다시 찍기).
- 노트북 go.sh 시험: ARM64 이미지를 qemu 로 돌리면 DDS 통신이 안 돼 prep 이 멈춘다(노트북 한정, go.sh 는 경고 후 끝까지 진행). x86 시뮬 컨테이너에서 pgm+yaml 만 지도 prep 5.8 s, 재실행 0.15 s 재사용, 지도 바뀌면 재생성 확인.
- 실습 중 추가 변경(같은 날):
  - 출발 뒤 다시 맞출 때(SWB 재출발·위치 후보 바뀜) 처음 주행 방향 유지(b7b7914). 시뮬 SWB 180° 돌림 → 처음 방향으로 돌아서 완주.
  - **레이스라인 기본 clear 0.30→0.22, kmax 1.25→1.7**(커브 안쪽으로, 사용자 요청, c813ca6). 플래너 벽 여유(C_SOFT)도 같은 값. 시뮬 헤어핀+박스 61.4 s(덕트 여유 3.6 cm), 복잡 62.4 s(6 cm) 무접촉.
    예전 값은 `clear:=0.30 kmax:=1.25`. run.sh 재사용 판정에 RLDEF 포함(기본값 바뀌면 미리 만든 레이스라인 재생성).
  - 커브 감속 alat 1.2 를 기본으로 넣었다가 **실차에서 더 이상해져 되돌림**(ec456a6, 기본 2.2 = 감속 없음). `alat:=` 옵션만 남김.
  - 지도 이상(p1~p3): 트랙 안 사람이 많아 지도에 찍힘 → given 의 잡점 지우기 302개·레이스라인 실패. 조교 지도는 깨끗할 것(사용자). 연습은 `race skip p3 [skip_raceline:=false]`(변환 없이 저장 지도+궤적).
  - 사용자는 시작 때 항상 `race rviz` 로 2D Pose Estimate 를 직접 준다.

## 2026-12-15 시험 전날 준비 (exam 브랜치)
- **go.sh: 돌고 있던 다른 컨테이너를 묻지 않고 멈춤**(0cdf9ef, 지우지 않음, `sudo docker start 이름`으로 복구 가능). 앞사람 노드가 도메인 0 에서
  /limo/ack_cmd·/initialpose·/map 등을 내 섞이는 것 방지. 노트북에서 가짜 컨테이너로 확인. 호스트에서 직접 돌린 남의 ROS 프로그램(드라이버 이름 아닌 것)은 안 잡음.
- **처음 출발 전 안내**(738919b, controller.start_banner, 처음 출발 전에만): localizer `[위치 OK] 수동 지정 완료 (2D Pose Estimate)` →
  SWB 가운데면 `[대기] 위치 OK → 조종기 SWB 를 위로 올리세요` → 위면 `===== 준비 완료: Enter = 출발 =====`. 상태 바뀌면·5 s 마다 다시, 2D Pose 다시 찍으면 처음부터.
  시뮬 `.sim_tmp/banner_test.sh`(가짜 SWB 3→1, /initialpose 재발행, Enter) 확인. log_summary 가 `[위치 OK] 수동 지정` 도 셈.
  주의: SWB 가 미리 위면 자동 찾기 확정으로 2D Pose 전에 '준비 완료'가 먼저 뜰 수 있음 → `[위치 OK]` 다음 '준비 완료'를 보고 Enter.
- SWB 동작 정리(코드 확인): Enter 전엔 SWB 위치 무관(출발 안 함). Enter 때 SWB 위 = 바로 출발, 가운데 = 일시정지 처리 + 반경 1 m 자동 재위치(2D Pose 대신) → SWB 올리면 확정 후 출발.
  사용자 순서 = 2D Pose → SWB 위 → 터미널 1 클릭 → Enter(실수 대비 '가운데 Enter 시 2D Pose 유지'는 사용자가 불필요하다고 함, 미구현).
- 사용자 운용 결정: 출발은 항상 `race rviz` + 2D Pose, **RViz 는 켠 채 주행**(실차에서 차이 없었음) → Enter 전 터미널 1 클릭 필수.
  실습 지도는 `race skip p4 [skip_raceline:=false]`, 시험 방식 확인은 `race given p4g`.
- **시험 준비 방식(사용자 결정)**: 조교 지도를 전날 받으면 노트북에서 레이스라인까지 만들어 확인(그림) → 지도+레이스라인을 `maps/given/` 에 넣어 push →
  시험장에서는 go.sh + 2D Pose + Enter 만. 노트북에서 만든 레이스라인을 로봇에서 쓰는 것은 문제없음(사용자, 12-09 의 'LIMO 안에서 생성' 방침 대체).
  `race given 지도` 는 옆에 `지도_raceline.csv` 가 있으면 그대로 사용. **단 `clear:=`/`kmax:=` 를 붙이면 그 파일을 무시하고 재생성** → 값을 바꾸려면 기본값을 맞춰 둘 것.
- 바깥 벽 걱정(사용자): 원인은 조향 부족(보정값이 11-18 로봇 것, 지연 0.14 s, 커브 감속 없음)으로 추정. kmax 1.7(반경 0.59)은 한계 0.52 에 가까워 바깥 쪽엔 오히려 불리할 수 있음.
  커브 감속(alat 1.2)은 실차에서 출렁임·BLOCK 정지로 악화(추정: 저속 → lookahead 짧아짐). 내일 `[조향 자동보정]` 배율·`o=`·0.30/1.25 비교로 판단.
- 깊이 카메라 주행: 시험 전 도입 안 함(Jetson 부하, 근거리 못 봄, 시야 좁음, 2D 지도와 무관, 검증 시간 없음). 라이다보다 낮은 장애물이면 보조로만 의미.
- 제출(나중에): Docker 이미지 + 코드 + 실행 방법 README.md 를 압축 하나로. 이미지 ARM64 tar 약 350 MB. 지도·설정 확정 뒤 그 버전으로 묶기.
- 나중 요청 시: pgm → Gazebo world 변환 도구(조교 지도로 시뮬, 덜 꺾이는 로봇 SIM_STEER_GAIN 로 바깥 벽 비교).
- 마지막 실습 확인 목록: SWB 가운데 control_mode=3, SWB 정지 후 다시 놓아도 처음 방향, 커브 바깥 벽·조향 배율, 장애물 2개, Wi-Fi 끈 상태 전체 흐름, Ctrl+C 후 재시작, 명령~READY 시간, RViz 켬/끔 plan ms.
- **하한 5 cm → 3 cm 되돌림**(사용자 요청, 마지막 실습 중): C_HARD = 원 반경 +0.0325(0.154). 5 cm 버전 실차에서 정지 후 재출발 때 벽에 박는 일이 있었음(원인 미확정, 2D Pose 는 정상이었다고 함).
- **조향 자동보정 기본 끔**(사용자 결정, 실차에서 끈 쪽이 나아 보임): learn 기본 false → 배율 0.725·0점 -0.0065(calib_pro_1118) 고정. 켜려면 `learn:=true`(python3 는 `--learn`). 이전 절들의 '기본 켬'은 옛 내용.
- **옵션 2개 추가(기본 끔, 기존 동작 그대로)**: `fast:=true`(lattice 에서 횡이동 한도 밖 쌍의 여유 계산 생략, 고르는 경로 동일 120/120, 노트북 30→15 ms),
  `sight:=true`(지도로 레이스라인 시야를 미리 계산해 앞이 가린 커브에서 감속, 1.6 m 이상 보이면 1.0, 최저 0.5 m/s). python3 는 `--fast --sight`.
  시뮬 커브 직후 중앙 박스(`.sim_tmp/tracks/hpc_*`): 끔 62.1 s·박스 여유 0.160, 둘 다 켬 71.2 s·0.155, 둘 다 무접촉 → sight 는 시뮬에서 이득 확인 못 함(랩만 +9 s).
- 실차(사용자, 커브 직후 중앙 장애물): 기본 설정은 충돌, `clear:=0.30 kmax:=1.25 learn:=false slow:=true` 는 잘됨. 어느 항목 덕분인지는 미확인.
- **fast/sight 옵션 제거**(사용자 요청, 실차에서 다시 충돌이 늘어 추가 전 상태로 되돌림): 주행 코드 = 4e73d43 과 동일. 필요하면 44ba5b5 에 남아 있음. 충돌이 늘어난 원인은 미확인(배터리·장애물 간격·하한 3/5 cm 의심).
- **실차 기본값 변경(사용자 결정)**: clear 0.30 / kmax 1.25 / slow 켬(벽·장애물 가까운 곳 감속) / learn 끔 / 하한 3 cm / 속도 1.0 → 실차에서 잘된 명령과 같음. 이전 0.22/1.7·감속 끔은 `clear:=0.22 kmax:=1.7 slow:=false`.
  run.sh: 기본값과 같은 clear/kmax 를 붙여도 미리 만든 레이스라인을 그대로 쓴다(RLOPT 에서 제외). RLDEF=clear0.30_kmax1.25.
  주의: 이 변경 전에 `race map` 으로 만든 `maps/given/*g_raceline.csv` 는 0.22/1.7 선이라 `fresh` 로 한 번 새로 만들 것. 조교 지도 레이스라인은 새 기본값으로 만들 것.
  시뮬 커브 직후 중앙 박스 2개: 66.8 s, 덕트 0.154·박스 0.133 m, 접촉·탈출 0(이전 기본 62.1 s, 덕트 0.094·박스 0.160).
- **조향 배율 기본 0.725 → 0.65**(사용자 결정, 12-15 밤): `config/robots/calib_pro_exam.yaml` 추가(calib:=auto 가 이름순 마지막 = 이 파일). 원래 값은 `steer:=0.725`. 속도 기본은 1.0 그대로. 실차 미검증.

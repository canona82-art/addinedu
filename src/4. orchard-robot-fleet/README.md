# 감귤 수확 과수원 운반로봇 관제 (Vic Pinky × 2, ROS 2 Jazzy)

운반로봇 2대(D1, D2)를 PC 한 대에서 관제하는 프로젝트입니다. 관리자 웹 화면에서 작업을 배정하면 두 로봇이 충전소에서 대기장소로 이동합니다. 작업자가 휴대폰 앱으로 호출하면 D1이 작업자 옆으로 오고, 바구니를 실은 뒤 [보내기]를 누르면 선별장까지 자율주행합니다. 로봇 위치와 도착 알림은 두 화면에 실시간으로 표시됩니다.

![시나리오 경로](docs/img/map_routes.jpg)

| 관리자 화면 (대시보드) | 관리자 화면 (작업 할당·동선) | 작업자 앱 |
|---|---|---|
| ![](docs/img/manager_dashboard.jpg) | ![](docs/img/manager_assign.jpg) | ![](docs/img/worker_coming.jpg) |

## 시연 영상 (×3 배속)

| 영상 | 내용 |
|---|---|
| [대기_3배속.mp4](../../동영상/4.%20orchard-robot-fleet/대기_3배속.mp4) | 관리자 [배정 전송] → D1 출발, D1이 문2를 지나면 D2 출발 → 두 대 대기장소 정렬 (관리자 화면 + 실제 주행) |
| [호출_운반_3배속.mp4](../../동영상/4.%20orchard-robot-fleet/호출_운반_3배속.mp4) | 작업자 [운반로봇 호출] → D1 호출 위치 도착 → 바구니 적재 후 [보내기] → 문3·문1 지나 선별장 도착 알림 (관리자 화면 + 작업자 앱 + 실제 주행) |

화면 녹화와 스마트폰 촬영을 같은 시각에 맞춰 나란히 붙였고, 적재를 기다리는 구간 12초는 잘랐습니다.

## 시나리오

1. **배정** — 관리자 [동선 자동 생성] → [배정 전송] → D1, D2가 차례로 충전소에서 문2를 지나 대기장소로 이동
2. **호출** — 작업자 앱에서 바구니 수를 고르고 [운반로봇 호출] → D1이 호출 위치로 이동 (작업자 앱에 실시간 위치·남은 시간)
3. **운반** — [적재 완료 · 선별장으로 보내기] → D1이 아래 통로 → 문3 → 오른쪽 통로 → 문1 → 선별장으로 이동
4. **도착 알림** — 관리자 화면에 실시간 위치와 "D1 선별장 도착" 알림

## 시스템 구성

```mermaid
flowchart LR
  subgraph Robots["로봇 (Raspberry Pi 5)"]
    R1["robot1 / D1<br/>ns_bringup"]
    R2["robot2 / D2<br/>ns_bringup"]
  end
  subgraph PC["PC (Ubuntu 24.04, ROS 2 Jazzy)"]
    N1["Nav2 robot1<br/>AMCL + 경로·주행"]
    N2["Nav2 robot2"]
    M["주행용 지도 서버<br/>/robotN/map_nav"]
    F["fleet_manager.py<br/>미션·교통 규칙·HTTP 8090"]
  end
  UI1["관리자 UI<br/>manager.html"]
  UI2["작업자 앱<br/>worker.html (휴대폰)"]
  R1 <-->|"/scan /odom TF /cmd_vel"| N1
  R2 <--> N2
  M --> N1 & N2
  F -->|"navigate_to_pose, /cmd_vel"| N1 & N2
  F <-->|"/api/*"| UI1 & UI2
```

- 로봇에서는 bringup(모터·라이다)만 실행하고, Nav2와 관제는 PC에서 실행합니다.
- 두 로봇은 namespace `/robot1`, `/robot2`로 구분하고, `ROS_DOMAIN_ID=11`, `ROS_STATIC_PEERS`로 PC와 연결합니다 (Wi-Fi 5 GHz).

## 폴더 구조

```
orchard-robot-fleet/
├── pc/                         # PC 의 ~/multi/ 에 복사
│   ├── fleet_manager.py        # 관제 서버: 미션(직진·회전·Nav2), 2대 교통 규칙, 웹 서버(8090)
│   ├── add_robots_layer.py     # nav2_params_ns.yaml → 로봇별 nav2_params_robotN.yaml 생성
│   ├── ns_nav2.launch.xml      # 로봇 한 대의 Nav2 (AMCL + 경로·주행)
│   ├── ns_map_nav.launch.xml   # 주행용 지도를 /<ns>/map_nav 로 띄움
│   └── ui/
│       ├── manager.html        # 관리자 화면 (/manager)
│       └── worker.html         # 작업자 앱 (/worker)
├── robot/                      # 각 로봇(Raspberry Pi)에 복사
│   ├── ns_bringup.launch.xml   # namespace bringup (로봇의 ~/multi/)
│   └── udev/99-vic-pinky.rules # /dev/rplidar, /dev/motor 고정 이름
├── maps/                       # PC 의 ~/maps/ 에 복사
│   ├── final_map_1214_amcl.*   # 위치 추정(AMCL)용: 실제 벽·물체 그대로
│   └── final_map_1214_nav2.*   # 길 찾기용: 다닐 구역만 흰색 + 10 cm 가상벽
└── docs/img/                   # README 그림
```

시연 영상(×3 배속 MP4)은 저장소 최상위 `동영상/4. orchard-robot-fleet/`에 있습니다.

`pc/` 에는 위 파일 외에 다음 설정 파일도 들어 있습니다.

| 파일 | 내용 |
|---|---|
| `localization_ns.launch.xml` | vicpinky_navigation 의 localization launch 사본 (lifecycle manager 이름만 `lifecycle_manager_localization`) |
| `nav2_params_ns.yaml` | vicpinky 원본 nav2_params 사본, 노드 키 앞에 `/**/`. `add_robots_layer.py` 의 입력 |
| `nav2_view_robot1.rviz`, `nav2_view_robot2.rviz` | 로봇별 RViz 설정 |

## 설치 (한 번만)

전제: 로봇 2대와 PC 모두 Ubuntu 24.04 + ROS 2 Jazzy + vic_pinky 패키지(`vicpinky_bringup`, `vicpinky_navigation`) 설치.

```bash
# PC
mkdir -p ~/multi ~/maps
cp -r pc/* ~/multi/
cp maps/* ~/maps/
python3 ~/multi/add_robots_layer.py robot1      # → ~/multi/nav2_params_robot1.yaml
python3 ~/multi/add_robots_layer.py robot2      # 출력에 map_topic = /robotN/map_nav 확인

# 각 로봇
mkdir -p ~/multi && cp robot/ns_bringup.launch.xml ~/multi/
sudo cp robot/udev/99-vic-pinky.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
```

PC 의 `~/alias_setting.sh` 예 (모든 PC 터미널에서 먼저 `vicmulti`):

```bash
alias vicmulti='vicpinky; export ROS_STATIC_PEERS="192.168.0.2;192.168.0.138"'
```

## 실행 순서

| 터미널 | 위치 | 명령 |
|---|---|---|
| 1 | 로봇1 `ssh vic@192.168.0.2` | `sudo iw wlan0 set power_save off` → `export ROS_STATIC_PEERS="192.168.0.218"` → `ros2 launch ~/multi/ns_bringup.launch.xml ns:=robot1` |
| 2 | 로봇2 `ssh vic@192.168.0.138` | 같은 준비 → `ROS_DOMAIN_ID=11 ros2 launch ~/multi/ns_bringup.launch.xml ns:=robot2` |
| 3 | PC | `ros2 launch ~/multi/ns_nav2.launch.xml ns:=robot1 map:=$HOME/maps/final_map_1214_amcl.yaml params_file:=$HOME/multi/nav2_params_robot1.yaml` |
| 4 | PC | `ros2 launch ~/multi/ns_map_nav.launch.xml ns:=robot1` |
| 5 | PC | 3번을 robot2 로 (`nav2_params_robot2.yaml`) |
| 6 | PC | `ros2 launch ~/multi/ns_map_nav.launch.xml ns:=robot2` |
| 7 | PC (선택) | `rviz2 -d ~/multi/nav2_view_robot1.rviz --ros-args -r __ns:=/robot1 -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static` |
| 8 | PC | `python3 ~/multi/fleet_manager.py` (robot1 만: `python3 ~/multi/fleet_manager.py robot1`) |

- 정상: Nav2 터미널마다 `Managed nodes are active` 2번, 지도 터미널 1번, 관제 로그 `지도 수신(map_nav)`.
- 화면: 관리자 `http://localhost:8090/manager`, 작업자(휴대폰) `http://<PC IP>:8090/worker`. 안 열리면 `sudo ufw allow 8090`.
- 시작: 로봇을 충전소에 나란히 아래(문 쪽)를 보게 놓고 → [초기 위치 설정] → [동선 자동 생성] → [배정 전송].
- 끄기: RViz → 관제 → 지도·Nav2 → 로봇 bringup (Ctrl+C).
- bringup 이 비정상 종료되어 바퀴가 잠기면 로봇에서:
  `python3 -c "from vicpinky_bringup.zlac_driver import ZLACDriver; d=ZLACDriver('/dev/motor',115200,1); d.begin(); d.disable()"`

## 관제 서버 API (`fleet_manager.py`, 포트 8090)

| 요청 | 화면 버튼 | 동작 |
|---|---|---|
| `GET /api/state` | 두 화면이 0.4초마다 | 로봇 위치·상태·진행 단계·통신 지연 |
| `POST /api/init` | 관리자 [초기 위치 설정] | AMCL 위치를 충전소로 |
| `POST /api/assign` | 관리자 [배정 전송] | D1 → D2 순서로 대기장소 이동 |
| `POST /api/worker_call` `{baskets}` | 작업자 [운반로봇 호출] | D1 을 호출 위치로 (D1 이 대기장소에 있을 때만) |
| `POST /api/worker_send` `{dest:"sort"}` | 작업자 [선별장으로 보내기] | D1 을 선별장으로 |
| `POST /api/worker_cancel` | 작업자 [호출 취소] | D1 그 자리 정지 |
| `POST /api/home` | 관리자 [출발 위치로 복귀] | D2 먼저, 도착 후 D1 |
| `POST /api/stop` | 관리자 [정지] | 모든 로봇 정지 |

HTML 파일을 서버 없이 직접 열면 시연 애니메이션으로 동작합니다.

## 핵심 기술

### 1. 지도 두 개 — 위치 추정용과 길 찾기용 분리
- `final_map_1214_amcl`: SLAM 결과를 93° 회전, 칸막이벽 교차점을 (0, 0)으로 맞추고 문 3개를 0.9 m 열린 상태로 그린 실제 벽 지도. Nav2 `map:=` 으로 AMCL 이 사용.
- `final_map_1214_nav2`: 다닐 구역만 흰색, 나머지 회색 + 10 cm 가상벽. `ns_map_nav.launch.xml` 이 `/robotN/map_nav` 로 띄우고 global/local costmap 이 사용.
- 가상벽만 있는 지도로 AMCL 을 하면 열린 과수원에서 방향이 틀어졌음 → 분리 후 해결. 통로를 바꿀 때도 주행용 지도만 고치면 됨.

### 2. 로봇 구조에 맞춘 Nav2 설정 (`add_robots_layer.py`)
- Vic Pinky 는 구동 바퀴가 앞쪽 → 회전 중심(base_link)이 앞에 있고 뒤쪽이 반경 약 0.54 m로 휩쓸림.
- footprint 를 바퀴축 기준 비대칭으로: `[[0.15, ±0.25], [-0.55, ±0.25]]` (앞 0.10, 뒤 0.50, 반폭 0.20 m + 여유 5 cm, 실측 전 가정값).
- global inflation 1.0 m / scaling 2.5 (모퉁이에서 통로 가운데로), RotationShim + Regulated Pure Pursuit (0.22 m/s), 도착 오차 0.08 m, local costmap 에 static layer, transform_tolerance 3.0 s, 상대 로봇 가상 장애물용 robots_layer.

### 3. 하이브리드 주행 (`fleet_manager.py` 미션)
- 넓은 구간은 Nav2(`navigate_to_pose`), 문 앞뒤·좁은 통로는 정해진 동작:
  - `line`: 목표 선에서 벗어난 거리와 방향을 20 Hz 로 보정하며 직진 (최대 0.12 m/s)
  - `turn`: 제자리 회전 (최대 0.45 rad/s, 오차 3°, 20초 넘으면 실패)
  - 직진 중 라이다(`/robotN/scan_filtered`) 안전 정지: 앞 35 cm, 몸 폭 +5 cm 안에 물체가 있으면 멈춰 기다림
- 예: 배정 = 충전소에서 직진 → 문2 앞 왼쪽 회전 → 문 중심선 직진 → 통로 가운데로 비스듬히 직진 → Nav2 로 대기장소 → 아래로 회전.

### 4. 2대 운용 규칙
- 순차 출발: D1 이 문2 를 지나 x < -1.0 m 에 들어가면 D2 출발 (문은 한 대씩).
- 충전소 나란히 배치: D1 은 문 앞까지 곧게, D2 는 위쪽 넓은 곳(y 1.85)에서 옆으로 60 cm 옮긴 뒤 내려감.
- 복귀: D2 가 먼저 도착한 뒤 D1 출발.
- 접근 감시: 두 대가 모두 움직일 때 멈춤 거리(0.8 m + 지연 보정) 안이면 우선순위 낮은 로봇 일시정지.
- 통신 감시: 로봇 TF 가 PC 에 1.5초 넘게 안 오면 움직이는 로봇 모두 일시정지, 1초 정상 후 재개.

### 5. 화면 연동
- 두 화면이 `/api/state` 를 0.4초마다 읽어 실제 지도 좌표(m)를 D구역 그림 좌표(%)로 변환해 표시 (`realToD`).
- 상태 변화(호출 이동 → 도착, 선별장 출발 → 도착, 실패)를 알림과 대시보드 이상 알림에 기록.

## 좌표와 주요 위치 (지도 `final_map_1214`, 바퀴축 기준, 단위 m)

원점 (0, 0) = 세로 칸막이벽과 가로벽이 만나는 곳, +x 오른쪽, +y 위쪽.

| 위치 | D1 (robot1) | D2 (robot2) |
|---|---|---|
| 충전소 (출발) | (0.55, 2.125) 아래 방향 | (1.15, 2.125) 아래 방향 |
| 대기장소 | (-5.5, -0.85) | (-4.1, -0.85) |
| 호출 위치 | (-5.5, -3.6) | — |
| 선별장 하차 | (-2.7, 0.57) 왼쪽 방향 | — |
| 문 중심 (x = 0) | 문1 y 0.57 · 문2 y -0.65 · 문3 y -7.14 | |

현장에 맞게 고칠 값 (`pc/fleet_manager.py` 위쪽):

| 상수 | 기본값 | 뜻 |
|---|---|---|
| `HOME_REAR_GAP` | 0.20 | 충전소에서 로봇 뒤 끝 ↔ 위 벽 (벽에 붙이면 0.0) |
| `HOME_SIDE_GAP`, `HOME_BETWEEN` | 0.20, 0.20 | D1 옆면 ↔ 칸막이벽, 두 로봇 사이 |
| `AXLE_TO_FRONT`, `AXLE_TO_REAR`, `HALF_WIDTH` | 0.10, 0.50, 0.20 | 로봇 치수 (`add_robots_layer.py` 와 같게) |
| `DOOR1_Y`, `DOOR2_Y`, `DOOR3_Y` | 0.57, -0.65, -7.14 | 문 중심 (직진 끝 로그의 옆 오차가 한쪽으로 쏠리면 보정) |
| `AISLE_X`, `CALL_PT`, `SORT_PT` | -5.5, (-5.5, -3.6), (-2.7, 0.57) | 왼쪽 통로·호출 위치·선별장 |

## 개발 중 해결한 문제

| 현상 | 원인 | 해결 |
|---|---|---|
| 모퉁이에서 안쪽 벽으로 파고들다 실패 | 최단 경로 + DWB 경로 이탈 | inflation 1.0 m, RotationShim + RPP |
| 회전하다 벽에 부딪힘 | 앞바퀴 구동, 대칭 footprint | 비대칭 footprint, 회전 지점 고정 |
| 문 통과 때 바퀴가 문틀에 걸림 | Nav2 경로가 문 중심에서 치우침 | 문 중심선 직진 |
| 문 통과 직후 경로 계산 실패 | 통로 가운데로 틀며 뒤쪽이 벽 쪽으로 | 통로 가운데까지 비스듬히 직진 후 Nav2 |
| 호출 직진이 바깥으로 치우침 | 가상벽 지도로 AMCL | AMCL 용·주행용 지도 분리 |
| 나무 앞에서 멈춤 | 통로 한가운데에 실제 나무 줄 | 통로를 창가 쪽으로 60 cm 이동 |
| 2대 배정 때 충전소에서 실패 | 옆 로봇·오른쪽 벽 때문에 틀 공간 없음 | D1 직진, D2 는 넓은 곳에서 옆 이동 |
| 로봇 위치가 1~3초씩 끊김 | PC 가 다른 Wi-Fi(2.4 GHz)에 연결 | 5 GHz Wi-Fi로 고정 |

## 남은 과제
- 로봇 치수(바퀴축 → 앞·뒤 끝) 실측 후 footprint·상수 갱신
- 작업자 앱의 "다음 호출 들렀다 가기", "빈 채로 돌려보내기" 실제 연결
- 대시보드·선별 현황·작업 리포트의 수치는 시연 데이터 (수확·선별 로봇과는 아직 미연결)

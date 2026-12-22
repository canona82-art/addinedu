# VLA 모방학습 기반 Physical AI 엔지니어 양성과정 프로젝트

> 국비지원 부트캠프 (addinedu · 고용노동부 KDT) · 2026.06 – 2026.12
> 교육 동기 + Pinklab 강사진과 협업해 진행한 4개 프로젝트의 코드와 시연 영상입니다.

📄 **포트폴리오 PDF:** [VLA_모방학습_기반_Physical_AI_엔지니어_양성과정_포트폴리오.pdf](./VLA_모방학습_기반_Physical_AI_엔지니어_양성과정_포트폴리오.pdf)
🏆 **수료 · 수상:** 과정 수료(2026.12.22, 120일 · 960시간) · 최종 프로젝트 **최우수 프로젝트상** (감귤수확로봇) → [수료증_수상](#수료증--수상)

| # | 프로젝트 | 핵심 기술 | 코드 | 영상 |
|---|---|---|---|---|
| 1 | **IoT** · ESP32 스마트 주차 시스템 | ESP32, C++, TCP 바이너리 프로토콜, RFID | [src/1. IOT](./src/1.%20IOT) | [동영상/1. IOT](./동영상/1.%20IOT) |
| 2 | **Deep Learning** · AI 보행 분석 및 질환 진단 | YOLOv8-Pose, LSTM, OvR 앙상블, PyTorch | [src/2. DEEPLEARNING](./src/2.%20DEEPLEARNING) | [동영상/2. DEEPLEARNING](./동영상/2.%20DEEPLEARNING) |
| 3 | **자율주행** · Pinky 서비스 로봇 (라이다 기반 SLAM) | ROS2 Jazzy, Nav2, YOLOv8n, Raspberry Pi 5 | [src/3. SLAM](./src/3.%20SLAM) | [동영상/3. SLAM](./동영상/3.%20SLAM) |
| 4 | **농업 로봇** · 감귤 과수원 운반로봇 2대 관제 | ROS 2 Jazzy, Nav2 멀티 로봇, HTTP API, HTML/JS | [src/4. orchard-robot-fleet](./src/4.%20orchard-robot-fleet) | [동영상/4. orchard-robot-fleet](./동영상/4.%20orchard-robot-fleet) |

```
.
├── README.md
├── VLA_모방학습_기반_Physical_AI_엔지니어_양성과정_포트폴리오.pdf
├── 수료증_수상/      수료증.jpg, 최우수프로젝트상.jpg
├── src/
│   ├── 1. IOT/            parking.h, smart_parking.cpp, TCP_RFID.ino
│   ├── 2. DEEPLEARNING/   gait_analyzer.py, inference_ovr_gait.py, webcam_gait_analysis.py
│   ├── 3. SLAM/
│   │   ├── yolo_avoidance/   yolo_detector_node.py, dynamic_router_node.py
│   │   ├── wall_cleaning/    cleaning_runner.py, make_wall_path.py, wall_path.yaml, nav2_params_cleaning.yaml
│   │   └── launch_restore/   bringup_launch.xml, navigation_launch.xml
│   └── 4. orchard-robot-fleet/   (자체 README 포함)
│       ├── pc/        fleet_manager.py, add_robots_layer.py, Nav2 launch·params, ui/manager.html, ui/worker.html
│       ├── robot/     ns_bringup.launch.xml, udev 규칙
│       ├── maps/      AMCL용 · 주행용 지도
│       └── docs/img/  README 그림
└── 동영상/
    ├── 1. IOT/
    ├── 2. DEEPLEARNING/
    ├── 3. SLAM/
    └── 4. orchard-robot-fleet/   대기_3배속.mp4, 호출_운반_3배속.mp4
```

---

## 1. IoT · ESP32 스마트 주차 시스템

번호판 인식 AI 서버와 Wi-Fi TCP로 연결된 ESP32가 입·출차 차단기, RFID 요금 결제, 주차 현황 표시를 맡는 스마트 주차장입니다.
**담당:** 주차장 출입 제어 보드(Parking Access Control Board)의 HW 배선과 펌웨어(FW), 서버와의 TCP 통신

### 주요 기능
- 초음파 센서 4개로 입차 대기 · 입차 완료 · 출차 대기 · 출차 완료 감지
- 서보 모터 차단기 2개 (입차 / 출차), 통과 확인 후 천천히 닫힘
- RFID(MFRC522) 카드 잔액 차감 결제, 잔액 부족 시 개방 거부
- WS2812B 배열 LED로 주차면 6칸 표시(빈칸 파랑 / 점유 빨강) + 조도 센서 연동 조명
- I2C Character LCD로 차량번호 · 입차 시각 · 요금 표시
- 비상 수동 모드 스위치(전체 개방), 출차 알림 부저

### 입·출차 상태 머신
```
입차: IDLE ─(초음파1 감지)→ RECOGNIZING ─(번호판 인식 수신, 개방)→ PASSING ─(초음파2 통과 확인)→ IDLE
출차: IDLE ─(초음파3 감지)→ RECOGNIZING ─(요금 수신)→ ACTION_WAIT ─(RFID 결제 성공)→ PASSING ─(초음파4)→ IDLE
```
`delay()`로 기다리지 않고 상태 변수와 타이머로 단계를 넘겨, 입차와 출차를 동시에 처리합니다.

### TCP 바이너리 프로토콜 (Big Endian)
| Ver 1B | Type 1B | Command 2B | Request ID 4B | Payload Size 4B | Payload 0~256B |
|---|---|---|---|---|---|

| CMD | 방향 | 의미 |
|---|---|---|
| 0x10 / 0x11 | 보드 → 서버 | 입차 감지 / 입차 통과 완료 |
| 0x12 / 0x13 | 보드 → 서버 | 출차 감지 / 출차 통과 완료 |
| 0x20 | 서버 → 보드 | 번호판 인식 결과 (상태, 이벤트 ID, 차량번호 32B, 시각 20B) |
| 0x21 | 서버 → 보드 | 출차 요금 (상태, 이벤트 ID, 차량번호, 요금 4B) |
| 0x22 | 서버 → 보드 | AI 주차면 6칸 점유 여부 (EVENT) |

### 어려움과 극복
| 문제 | 해결 |
|---|---|
| 차체 굴곡 때문에 초음파 거리값이 튐 | 튀는 값을 버리고 여러 번 측정해 판단, 감지 시작 순간만 이벤트 전송, 1.5초 연속 미감지 시 통과 확정 |
| RGB LED를 달기에 I/O 핀 부족 | WS2812B 네오픽셀로 데이터선 1핀에 LED 여러 개 직렬 연결, LCD는 I2C(6핀 → 2핀) |
| 초음파 5V ↔ ESP32 3.3V 전압 차이 | 양방향 로직 레벨 컨버터 적용, Echo는 입력 전용 핀(34·35·36·39)에 배치 |
| 서버 무응답 · 통신 끊김 | AI 응답 7초 타임아웃 후 상태 초기화, Wi-Fi/서버 자동 재연결, 차단기 동작 중에도 패킷 수신 |

### 코드
| 파일 | 내용 |
|---|---|
| `parking.h` | 핀, 프로토콜 상수, 공유 변수와 함수 선언 |
| `smart_parking.cpp` | Big Endian 변환, 초음파 측정, 패킷 송수신, Wi-Fi/서버 연결 |
| `TCP_RFID.ino` | 입·출차 상태 머신, RFID 결제, LED · LCD · 서보 · 스위치 제어 |

> `smart_parking.cpp`의 `WIFI_SSID`, `WIFI_PASSWORD`, `SERVER_IP`를 본인 환경에 맞게 바꿔서 사용하세요.
> 라이브러리: FastLED, LiquidCrystal_I2C, ESP32Servo, MFRC522

---

## 2. Deep Learning · AI 실시간 보행 분석 및 질환 진단

걷는 영상(유튜브 · 웹캠)에서 관절 좌표를 뽑아, 6가지 보행 패턴(정상 · 파킨슨 · 뇌졸중 · 통증성 · 근병증 · 이상 보행)의 확률을 실시간으로 계산하는 진단 보조 시스템입니다.

### 파이프라인
```
영상 → YOLOv8-Pose (관절 17개 × (x, y) = 34차원) → 골반 중심 기준 정규화
     → 30프레임(약 1초) 버퍼 → 질환별 LSTM 6개 (OvR) → 합 100% 정규화 → 대시보드 + JSON 리포트
```

### 모델 구조 (GaitLSTM)
`입력 [30 × 34] → LSTM(hidden 128, 2층, dropout 0.2) → FC 64 → ReLU → Dropout 0.3 → FC 2`

### 어려움과 극복
| 문제 | 해결 |
|---|---|
| 단일 모델로 6개 질환을 학습하니 미세한 움직임을 구별하지 못함 | **One-vs-Rest 앙상블**: 질환마다 ‘맞다 / 아니다’만 판단하는 이진 분류 모델 6개 |
| 정상 데이터에 비해 질환 데이터가 매우 적음 (불균형) | 클래스 가중치를 최대 47배로 부여, 검증 정확도 최고 시점만 체크포인트 저장 |
| 사람이 화면에 없을 때 0 좌표가 쌓여 엉뚱한 확률이 나옴 | 사람이 감지될 때만 버퍼에 수집, 사라지면 버퍼와 표시값 초기화 |
| 영상이 길어질수록 메모리 누적 | `deque(maxlen=30)` 고정 버퍼 |
| 새 질환을 추가할 때마다 전체 재학습 필요 | OvR 구조라 기존 모델은 그대로 두고 모델 하나만 추가 |

### 코드
| 파일 | 내용 |
|---|---|
| `inference_ovr_gait.py` | 유튜브 영상을 받아 분석, 결과 영상(대시보드 패널 포함)과 JSON 저장 |
| `webcam_gait_analysis.py` | 웹캠 실시간 분석, `q`로 종료 시 측정 결과 JSON 저장 |
| `gait_analyzer.py` | 서버 연동용 세션 클래스. 여러 사람(track_id)별 실시간 · 누적 확률 계산 |

> 학습된 가중치(`model_*.pth`)와 데이터셋(GAVD)은 용량 문제로 포함하지 않았습니다. 코드 안의 `BASE_DIR`, `MODEL_DIR` 경로를 본인 환경에 맞게 바꿔서 사용하세요.
> 필요 패키지: `torch`, `ultralytics`, `opencv-python`, `numpy`, `yt-dlp`

---

## 3. 자율주행 · 돌봄 요양병원 Pinky 서비스 로봇

1.86 × 2.36 m 모형 요양원에서 실물 Pinky 로봇이 **사람 앞에서는 기다리고 의자는 돌아가는 주행**과 **벽을 따라 도는 청소 주행**을 하도록 구현했습니다. (5인 팀 프로젝트 중 자율주행 · AI 장애물 대응 · 청소 주행 담당)

**환경:** Raspberry Pi 5, ROS2 Jazzy, Nav2 (AMCL, Keepout 필터, Regulated Pure Pursuit), RPLidar, Picamera2, YOLOv8n

### 3-1. YOLO 장애물 대응 (`yolo_avoidance/`)
| 감지 | 판단 기준 | 로봇 동작 |
|---|---|---|
| 사람 | 가까움(박스 높이 35%↑) + 정면, 1회 감지 | 정지 → 5 cm 후진 → 3초간 안 보이면 남은 경로로 재출발 |
| 의자 | 가까움(30%↑) + 정면, 2회 연속 | 목표 취소 → 우회점 경유 후 목표 도착 |
| 신호 끊김 | YOLO 메시지 1.5초 없음 | 안전 정지 |

- `yolo_detector_node.py`: 카메라 + YOLOv8n으로 0.2초마다 판단, `/yolo_result` 발행. 추론 CPU 2코어 · 입력 320으로 배터리 절약
- `dynamic_router_node.py`: 기준점 순회와 정지 · 후진 · 우회 · 재출발 판단. 주행 중에만 `/yolo_enable`로 YOLO 켜기

```bash
ros2 launch pinky_bringup bringup_robot.launch.xml
ros2 launch pinky_navigation bringup_launch.xml map:=<지도 경로>/1f_map_f.yaml
ros2 launch pinky_navigation nav2_view.launch.xml
ros2 run pinky_vision yolo_detector_node
ros2 run pinky_vision dynamic_router_node
```

### 3-2. 벽면 청소 주행 (`wall_cleaning/`)
지도에서 벽으로부터 14 cm 떨어진 한 바퀴 경로(283점, 약 14 m)를 자동 생성하고, Nav2 Planner를 건너뛰어 Controller(FollowPath)에 직접 보냅니다. Planner를 거치면 벽 주변 비용 때문에 경로가 복도 가운데로 밀리기 때문입니다.

- `make_wall_path.py`: 지도 거리 변환으로 벽 등고선을 따 경로 생성 (`--offset 0.14 --lookahead 0.12 --block <엘리베이터 구역>`)
- `cleaning_runner.py`: 1 m씩 14구간으로 나눠 FollowPath 전송, 실패 시 현재 위치부터 재시도, planner 우회, 주행 중 파란 LED
- `nav2_params_cleaning.yaml`: 청소 전용 Nav2 파라미터

```bash
ros2 launch pinky_navigation bringup_launch.xml map:=<지도 경로>/1f_map_f.yaml params_file:=<경로>/nav2_params_cleaning.yaml
ros2 run pinky_led led_server
python3 cleaning_runner.py wall_path.yaml            # --loops 2, --no-led
```

### 3-3. `launch_restore/`
다른 기능(semantic perception, collision_monitor)이 추가된 launch 파일을 원래 Nav2 구성으로 되돌린 `bringup_launch.xml`, `navigation_launch.xml`

### 어려움과 극복
| 문제 | 원인 | 해결 → 결과 |
|---|---|---|
| 멀리 있는 사람에게도 정지 | 화면에 보이면 모두 장애물로 판단 | 박스 높이 · 중심 필터 → 가까운 정면의 사람만 정지 |
| 사람 판넬에 부딪힘 | 늦은 정지, 가까우면 판넬이 시야 밖으로 벗어남 | 1회 감지 즉시 정지, 5 cm 후진, 3초 확인 후 재출발 |
| 의자 우회 중 오류 104 | 우회점이 너무 가깝고 전역 costmap에 라이다 층 없음 | 우회점 이동, obstacle_layer 추가 → **2회 연속 완주** |
| 청소 출발 직후 정지 | 벽과 3 cm, `collision ahead` 151회 | 벽 간격 0.11 → 0.14 m, costmap 해상도 0.03 → 0.02 |
| 우회 이동 즉시 실패 | goal checker 2개, 이름 미지정 | Planner 경로 + FollowPath에 판정기 직접 지정 |
| U턴 · 모서리마다 실패 | 1초 예상 궤적이 벽 안쪽으로 그려짐 | 검사 시간 조정과 lookahead 조정 → **구간 실패 15 → 9 → 0회, 한 바퀴 약 3분** |
| 재시도 때 되돌아감 | 구간을 처음부터 재전송 | 현재 위치 12 cm 안의 경로 점부터 이어서 주행 |

---

## 4. 농업 로봇 · 감귤 과수원 운반로봇 2대 관제

> 🏆 최종 프로젝트 발표회 **최우수 프로젝트상** 수상 (2026.12.22, [수료증 · 수상](#수료증--수상))

감귤 수확·선별 로봇 팀 프로젝트(5인) 중 **관제 UI · 작업자 앱 · 운반로봇 2대(Vic Pinky)의 자율주행과 관제**를 맡았습니다. 관리자 화면에서 [배정 전송]을 누르면 두 로봇이 차례로 대기장소로 이동하고, 작업자가 휴대폰 앱으로 호출하면 D1이 와서 바구니를 싣고 선별장까지 자율주행합니다.

**환경:** PC(Ubuntu 24.04, ROS 2 Jazzy, Nav2 × 2) + 로봇 2대(Raspberry Pi 5, ZLAC 모터, RPLIDAR C1), 관제 서버 `fleet_manager.py`(HTTP 8090), 관리자 `manager.html` · 작업자 `worker.html`

### 핵심 기술
- **지도 분리:** 위치 추정(AMCL)은 실제 벽 지도, 길 찾기(costmap)는 다닐 구역 + 10 cm 가상벽 지도
- **로봇 구조에 맞춘 Nav2:** 앞바퀴 구동이라 비대칭 footprint, inflation 1.0 m, RotationShim + Regulated Pure Pursuit
- **하이브리드 주행:** 넓은 곳은 Nav2, 문·좁은 통로는 직진(20 Hz 보정)·제자리 회전, 직진 중 라이다 안전 정지(앞 35 cm)
- **2대 운용 규칙:** 순차 출발(문은 한 대씩), 충전소 배치, 복귀 순서, 접근 감시(0.8 m), 통신 감시(TF 1.5초)
- **화면 연동:** 두 화면이 `GET /api/state`를 0.4초마다 읽어 로봇 위치와 도착 알림 표시

### 어려움과 극복
| 문제 | 원인 | 해결 |
|---|---|---|
| 모퉁이에서 안쪽 벽으로 파고듦 | 최단 경로 + DWB 경로 이탈 | inflation 1.0 m, RotationShim + RPP |
| 회전하다 벽에 부딪힘 | 앞바퀴 구동인데 대칭 footprint | 비대칭 footprint, 회전 지점 고정 |
| 문 통과 때 문틀에 걸림 · 직후 경로 실패 | Nav2 경로가 문 중심에서 치우침 | 문 중심선 직진 → 비스듬히 직진 후 Nav2 |
| 호출 직진이 바깥으로 치우침 | 가상벽 지도로 AMCL | AMCL용·주행용 지도 분리 |
| 2대 배정 때 충전소에서 실패 | 옆 로봇·벽 때문에 틀 공간 없음 | D1 직진, D2는 넓은 곳에서 옆 이동 |

설치·실행 순서, API, 좌표는 [src/4. orchard-robot-fleet/README.md](./src/4.%20orchard-robot-fleet/README.md)에 정리했습니다.

---

## 수료증 · 수상

| 구분 | 내용 |
|---|---|
| 교육과정 | (산대특) ROS2 · VLA 기반 Physical AI 로봇&자율주행 SW개발 부트캠프 (응용SW엔지니어링) |
| 교육기관 · 기간 | 애드인에듀 아카데미 구로가산센터 · 2026.06.25 – 2026.12.22 (120일 / 960시간) |
| 수료 | 국민내일배움카드 훈련과정 수료 (2026.12.22) |
| 수상 | **최우수 프로젝트상** · 감귤수확로봇(자동 과수 작업 시스템), 5인 팀 (위 4번 프로젝트) |

<p>
  <img src="./수료증_수상/수료증.jpg" alt="수료증" width="380">
  &nbsp;
  <img src="./수료증_수상/최우수프로젝트상.jpg" alt="최우수 프로젝트상" width="380">
</p>

---

## 기술 스택
`C++` `Arduino(ESP32)` `Python` `PyTorch` `YOLOv8` `OpenCV` `ROS2 Jazzy` `Nav2` `Raspberry Pi 5` `TCP/UDP` `HTTP REST API` `HTML/JavaScript`

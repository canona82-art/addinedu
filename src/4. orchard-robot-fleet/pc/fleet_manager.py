#!/usr/bin/env python3
"""
fleet_manager.py  — Vic Pinky 관제 노드 + 간단한 웹 UI  (PC 에서 실행, vicmulti 터미널)

기능
  1) 지도에서 내 위치 클릭 → [1대 호출] → 가장 가까운(경로 길이 기준) 대기 로봇이 옴
  2) [2대 호출] → 가까운 로봇은 호출 위치로, 다른 로봇은 같은 경로상 '뒤쪽 대기 지점'으로.
     뒤 로봇은 앞 로봇이 출발해 어느 정도 나간 뒤 출발 (순차)
  3) 도착한 로봇을 지도 클릭 → [보내기] 로 목적지로 보냄 → 앞 로봇이 충분히 비켜나면
     대기하던 로봇이 호출 위치로 전진
  + [초기 위치 설정](AMCL 초기화) [대기 위치로 복귀] [모두 정지]
  + 접근 감시(2대일 때만): 두 로봇이 모두 움직이는 중 '멈춤 거리' 이내 → 우선순위 낮은 로봇 일시정지, 멀어지면 재개
      멈춤 거리 = 0.8 m + 최고속도 × (두 로봇 위치 지연 합)  (지연이 클수록 더 일찍 멈춤, 최대 1.6 m)
  + 통신 감시: 관제 대상 로봇의 odom TF 가 PC 에 1.5 s 넘게 안 들어오면 '위치 불확실' → 움직이는 로봇 모두 일시정지,
      1 s 이상 정상 수신되면 자동 재개. (도착 간격은 PC 시계로만 재므로 시계 동기화와 무관)

실행:  python3 ~/multi/fleet_manager.py                 → 2대 (robot1, robot2)
       python3 ~/multi/fleet_manager.py robot1          → robot1 한 대만 관제 (robot2 는 무시)
       python3 ~/multi/fleet_manager.py robot2          → robot2 한 대만
       브라우저에서 http://localhost:8090
"""
import json
import math
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ------------------------------------------------------------------ 설정
ALL_ROBOTS = ['robot1', 'robot2']
# 명령줄에 robot1 / robot2 를 적으면 그 로봇만 관제. 안 적으면 2대 모두.
ROBOTS = [a for a in sys.argv[1:] if a in ALL_ROBOTS] or list(ALL_ROBOTS)
# ---- 12-14 지도(final_map_1214_nav): (0,0) = 세로 칸막이 벽과 가로 벽이 만나는 곳, +x 오른쪽, +y 위쪽
# ---- 로봇 기하: 구동 바퀴가 앞쪽. base_link = 바퀴축 중심 = 제자리 회전 중심 (위치·좌표는 모두 바퀴축 기준)
#      제자리 회전하면 뒤쪽이 크게 휩쓸며 돎 (반경 = √(뒤 길이² + 반폭²) ≈ 0.54 m). 실측해서 고칠 것
AXLE_TO_FRONT = 0.10   # 바퀴축 → 앞 끝
AXLE_TO_REAR = 0.50    # 바퀴축 → 뒤 끝
HALF_WIDTH = 0.20      # 폭 40 cm 의 절반
# ---- 지도에서 잰 벽 면
DIV_FACE_X = 0.15      # 세로 칸막이 벽의 오른쪽 면
TOP_FACE_Y = 2.825     # 오른쪽 통로 맨 위 벽 면
BAND_TOP_Y = -0.15     # ㄷ자 위쪽 가로 구역의 윗면 (가로 벽 아래 면)
BAND_LEFT_X = -5.5     # ㄷ자 왼쪽 경계
DOOR2_Y = -0.65        # 문2 가운데
DOWN, LEFT, RIGHT, UP = -math.pi / 2, math.pi, 0.0, math.pi / 2
# 출발 위치(충전소): 오른쪽 통로 맨 위, 아래를 봄. 나란히(옆으로) 둠 (12-15 13:33 사용자 결정: 위치 고정)
#   HOME_REAR_GAP: 뒤 끝 ↔ 위 벽, HOME_SIDE_GAP: robot1 옆면 ↔ 칸막이 벽, HOME_BETWEEN: 두 로봇 사이. 실제 놓은 대로 고칠 것
HOME_REAR_GAP = 0.20
HOME_SIDE_GAP = 0.20
HOME_BETWEEN = 0.20
HOMES = {'robot1': (DIV_FACE_X + HOME_SIDE_GAP + HALF_WIDTH, TOP_FACE_Y - HOME_REAR_GAP - AXLE_TO_REAR, DOWN)}
HOMES['robot2'] = (HOMES['robot1'][0] + 2 * HALF_WIDTH + HOME_BETWEEN, HOMES['robot1'][1], DOWN)
# 오른쪽 통로 위쪽(y > 1.6)은 폭이 약 2 m(오른쪽 벽 x≈2.15) → robot2 는 여기서 옆으로 옮겨 문 앞 x 에 맞춤.
# y 1.5 아래는 오른쪽 벽이 x≈1.45 라 robot2 자리(x 1.15)에서 틀면 뒤쪽이 벽에 닿음
SHIFT_Y = 1.85          # robot2 가 옆으로 옮기는 높이 (몸 아래 끝 1.65 > 1.6, 회전 때 뒤쪽 위 끝 2.39 < 벽 2.825)
# 대기장소: ㄷ자 위 구역 왼쪽, 아래를 봄. 뒤 끝이 위 벽에서 20 cm, robot1 옆면이 왼쪽 경계에서 20 cm, 두 로봇 사이 60 cm
# 12-15: ㄷ자 왼쪽 띠 가운데(x≈-4.8)에 실제 나무 줄이 있음 → 통로를 나무 줄 서쪽(x -5.95~-5.05)으로 옮김.
#        robot1 대기 위치도 통로 가운데 x 에 맞춰 호출 직진이 곧은 선이 되게 함
AISLE_X = -5.5          # 새 왼쪽 통로 가운데
WAITS = {
    'robot1': (AISLE_X, BAND_TOP_Y - 0.20 - AXLE_TO_REAR, DOWN),
    'robot2': (-4.1, BAND_TOP_Y - 0.20 - AXLE_TO_REAR, DOWN),
}
# 문 앞 회전 지점: 오른쪽 통로, 문2 가운데 높이, 옆면이 칸막이 벽 면에서 20 cm (12-14: 30 → 20, 뒤쪽 휩쓸림 여유 확보)
DOOR_GAP = 0.20
DOOR_PT = (DIV_FACE_X + DOOR_GAP + HALF_WIDTH, DOOR2_Y)
# 문 통과는 Nav2 대신 문 가운데 선(y = DOOR2_Y)을 따라 직진 (12-14: Nav2 경로가 한쪽으로 치우쳐 바퀴가 문틀에 걸릴 뻔함)
DOOR_IN_X = -0.6       # 문 가운데 선 직진은 여기까지 (뒤 끝 0.5 m 가 문틀(x 0~0.15)을 완전히 벗어남)
BAND_Y = -0.9          # ㄷ자 위 구역 가운데 높이 (윗면 -0.15, 아랫면 약 -1.65)
BAND_IN_X = -2.0       # 문 안쪽에서 가운데 높이로 비스듬히 직진해 들어갈 끝점 → 여기부터 Nav2
                       # (12-14: 문 바로 안에서 Nav2 가 가운데로 틀다가 뒤쪽이 위 벽 쪽으로 휩쓸려 abort)
SAFE_AHEAD = 0.35      # 직진(cmd_vel) 중 앞 끝에서 이 거리 안, 몸 폭 안에 라이다 점이 있으면 멈춰 기다림
LINE_V = 0.12          # 문 통과 직진 속도 (m/s)
DOOR_OUT_X = DOOR_PT[0] + 0.20   # 나올 때는 20 cm 더 들어가서 위로 회전 (뒤쪽이 아래 문틀 쪽으로 휩쓸리므로)
WAIT_ORDER = ['robot1', 'robot2']   # 대기장소로 갈 때: 안쪽(왼쪽) 자리 로봇 먼저. 복귀는 반대 순서
NEXT_AFTER_X = -1.0    # 배정: 앞 로봇이 문을 지나 x < -1.0 까지 들어가면 다음 로봇 출발
NEXT_AFTER_Y = 0.6     # 복귀: 앞 로봇이 문을 나와 y > 0.6 까지 올라가면 다음 로봇 출발
TURN_W = 0.45          # 제자리 회전 최대 각속도 (rad/s)
STOP_TOL = 0.04        # 회전 직전: 진행 방향으로 이만큼 넘게 지나치거나 덜 가면 직진/후진으로 바로잡음
                       # (Nav2 로 다시 보내면 뒤로 가려고 180° 돌 수 있어 위험 → cmd_vel 로 앞뒤로만 움직임)
TURN_TOL = math.radians(3)
TURN_TIMEOUT = 20.0


# ---- 12-15 작업자 호출 → 선별장 (D1 = robot1). 좌표는 바퀴축
CALL_ROBOT = 'robot1'
CALL_PT = (AISLE_X, -3.6, DOWN)          # 작업자(김철수) 호출 위치: ㄷ자 왼쪽 띠 가운데(x -5.5~-4.3), 아래를 봄
DOOR3_Y = -7.14                       # 문3 가운데 (ㄷ자 아래 띠 ↔ 오른쪽 통로)
BOTTOM_Y = -7.38                      # ㄷ자 아래 띠 가운데 (윗면 -6.65, 아랫면 -8.1)
SORT_TURN_PT = (AISLE_X, -6.5)          # 통로 아래 끝 회전 지점 (회전 중 실제 물체까지 약 16 cm)
SORT_MID_PT = (-4.6, -6.95)             # 모퉁이 지나 아래 띠로 들어가는 점
DOOR1_Y = 0.57                        # 문1 가운데 (오른쪽 통로 ↔ 위 구역 = 선별장)
DOOR1_PT = (DIV_FACE_X + DOOR_GAP + HALF_WIDTH, DOOR1_Y)   # 문1 앞 회전 지점 (0.55, 0.57)
SORT_PT = (-2.7, DOOR1_Y, LEFT)       # 선별장 하차 위치: 문1 지나 2.7 m (12-15: 1.2 m 더 왼쪽), 왼쪽을 봄


def mission_call(n):
    """대기장소 → 호출 위치: 왼쪽 띠를 따라 곧게 내려감 (정해진 직진, 라이다 정지)"""
    w = WAITS[n]
    return [('line', (CALL_PT[0], CALL_PT[1], math.atan2(CALL_PT[1] - w[1], CALL_PT[0] - w[0])))]


def mission_sort(n):
    """호출 위치 → 아래 띠 → 문3 → 오른쪽 통로 위로 → 문1 → 선별장"""
    # 12-15: 왼쪽 아래 모퉁이는 좁고(나무 줄·비스듬한 벽) Nav2 가 실패 → 정해진 직진·회전으로
    t, p = SORT_TURN_PT, SORT_MID_PT
    h1 = math.atan2(p[1] - t[1], p[0] - t[0])
    h2 = math.atan2(BOTTOM_Y - p[1], BAND_IN_X - p[0])
    diag = math.atan2(DOOR3_Y - BOTTOM_Y, DOOR_IN_X - BAND_IN_X)
    return [('line', (t[0], t[1], DOWN)),                             # 통로 따라 아래 끝까지 직진
            ('turn', h1), ('line', (p[0], p[1], h1)),                 # 모퉁이: 회전 → 아래 띠 쪽으로 비스듬히
            ('turn', h2), ('line', (BAND_IN_X, BOTTOM_Y, h2)),        # 아래 띠 가운데로
            ('line', (DOOR_IN_X, DOOR3_Y, diag)),                     # 문3 높이로 비스듬히
            ('line', (DOOR_OUT_X, DOOR3_Y, RIGHT)), ('turn', UP),     # 문3 가운데 선 따라 통과 → 위로 회전
            ('nav', (DOOR1_PT[0], DOOR1_PT[1], UP)), ('turn', LEFT),  # Nav2: 오른쪽 통로 위로 → 문1 앞에서 왼쪽 회전
            ('line', SORT_PT)]                                        # 문1 가운데 선 따라 선별장으로


def mission_in(n):
    """출발 위치 → 문 앞 → (왼쪽으로 90° 회전) → 문 가운데 선 따라 직진 → 대기장소 → (아래로 90° 회전)"""
    w = WAITS[n]
    diag = math.atan2(BAND_Y - DOOR2_Y, BAND_IN_X - DOOR_IN_X)
    return home_to_door(n) + [('turn', LEFT),
            ('line', (DOOR_IN_X, DOOR2_Y, LEFT)),           # 문 가운데 선 따라 문 통과
            ('line', (BAND_IN_X, BAND_Y, diag)),            # 통로 가운데 높이로 비스듬히
            ('nav', (w[0], w[1], LEFT)), ('turn', DOWN)]


def mission_out(n):
    """대기장소 → (오른쪽으로 90° 회전) → 문 안쪽 → 문 가운데 선 따라 직진 → 문 앞 → (위로 90° 회전) → 출발 위치 (위를 보고 도착)"""
    h = HOMES[n]
    diag = math.atan2(DOOR2_Y - BAND_Y, DOOR_IN_X - BAND_IN_X)
    return [('turn', RIGHT), ('nav', (BAND_IN_X, BAND_Y, RIGHT)),
            ('line', (DOOR_IN_X, DOOR2_Y, diag)),            # 통로 가운데에서 문 높이로 비스듬히
            ('line', (DOOR_OUT_X, DOOR2_Y, RIGHT)), ('turn', UP)] + door_to_home(n)   # 문 가운데 선 따라 문 통과 → 출발 위치


def home_to_door(n):
    """출발 위치 → 문2 앞 (아래를 봄). 문 앞과 같은 x(robot1)면 곧게 직진.
    아니면(robot2) 조금 내려와 → 왼쪽 회전 → 옆으로 직진해 문 앞 x 로 → 아래로 회전 → 직진"""
    h = HOMES[n]
    if abs(h[0] - DOOR_PT[0]) < 0.05:
        return [('line', (DOOR_PT[0], DOOR_PT[1], DOWN))]
    y = min(SHIFT_Y, h[1])
    side = LEFT if DOOR_PT[0] < h[0] else RIGHT
    return [('line', (h[0], y, DOWN)), ('turn', side), ('line', (DOOR_PT[0], y, side)),
            ('turn', DOWN), ('line', (DOOR_PT[0], DOOR_PT[1], DOWN))]


def door_to_home(n):
    """문2 밖 (DOOR_OUT_X, 문 높이, 위를 봄) → 출발 위치까지 곧게 비스듬히 (위를 보고 도착).
    (robot2 도 옆으로 옮기지 않음: 위쪽에서 위를 본 채 오른쪽으로 돌면 뒤쪽이 칸막이 벽에 닿음)"""
    h = HOMES[n]
    return [('line', (h[0], h[1], math.atan2(h[1] - DOOR2_Y, h[0] - DOOR_OUT_X)))]
CLEARANCE = 0.45       # 목표 지점은 벽/미확인 영역에서 이만큼 떨어져야 함 (footprint 반대각 ≈0.46 m)
SNAP_RADIUS = 1.0      # 클릭 위치가 벽에 너무 가까우면 이 반경 안의 가장 가까운 안전 지점으로 옮김
QUEUE_GAP = 1.2        # 대기 지점: 호출 위치에서 경로를 따라 뒤로 몇 m (중심 간 거리)
FOLLOW_START = 0.8     # 2대 호출 시 앞 로봇이 이만큼 움직이면 뒤 로봇 출발
CLEAR_CALL = 1.2       # 앞 로봇이 호출 위치에서 이만큼 멀어지고
CLEAR_FOLLOWER = 1.0   #   대기 로봇과도 이만큼 떨어지면 대기 로봇 전진
PAUSE_DIST = 0.8       # (기본) 둘 다 이동 중 이 거리 안이면 낮은 우선순위 일시정지
RESUME_DIST = 1.1      # (기본) 재개 거리. 실제로는 지연만큼 둘 다 늘어남
V_MAX = 0.25           # Nav2 max_vel_x (지연 동안 최대 이동 거리 계산용)
PAUSE_MAX = 1.6        # 멈춤 거리 상한
LAG_MAX = 3.0          # 지연 계산 상한 (시계가 틀어져도 멈춤 거리가 무한히 커지지 않게)
STALE_SEC = 1.5        # odom TF 가 이 시간 넘게 안 오면 '위치 불확실' (0.25 m/s × 1.5 s ≈ 0.4 m)
FRESH_SEC = 1.0        # 다시 이 시간 이상 정상이어야 재개
HTTP_PORT = 8090

MOVING = ('to_call', 'to_queue', 'to_dest', 'to_home', 'to_wait', 'to_sort')
KIND_STATE = {'call': 'to_call', 'queue': 'to_queue', 'dest': 'to_dest', 'home': 'to_home', 'wait': 'to_wait',
              'wcall': 'to_call', 'sort': 'to_sort'}
ARRIVED = {'call': 'at_call', 'queue': 'at_queue', 'dest': 'idle', 'home': 'idle', 'wait': 'at_wait',
           'wcall': 'at_call', 'sort': 'at_sort'}
PRIORITY = {'to_dest': 3, 'to_sort': 3, 'to_call': 2, 'to_wait': 2, 'to_home': 1, 'to_queue': 0}


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(path):
    return sum(dist(path[i], path[i + 1]) for i in range(len(path) - 1)) if path else math.inf


def point_back_along(path, gap):
    """경로 끝에서 gap(m)만큼 뒤로 간 지점 (x, y, yaw: 진행 방향). 경로가 짧으면 시작점."""
    if not path or len(path) < 2:
        return None
    acc = 0.0
    for i in range(len(path) - 1, 0, -1):
        seg = dist(path[i], path[i - 1])
        if acc + seg >= gap:
            t = (gap - acc) / seg
            x = path[i][0] + (path[i - 1][0] - path[i][0]) * t
            y = path[i][1] + (path[i - 1][1] - path[i][1]) * t
            yaw = math.atan2(path[i][1] - path[i - 1][1], path[i][0] - path[i - 1][0])
            return (x, y, yaw)
        acc += seg
    yaw = math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    return (path[0][0], path[0][1], yaw)


def end_yaw(path, fallback_from, to):
    if path and len(path) >= 2:
        a, b = path[max(0, len(path) - 6)], path[-1]
        if dist(a, b) > 0.05:
            return math.atan2(b[1] - a[1], b[0] - a[0])
    return math.atan2(to[1] - fallback_from[1], to[0] - fallback_from[0])


def build_clearance(grid):
    """OccupancyGrid(dict: w,h,res,data) → 각 칸에서 가장 가까운 '비어 있지 않은 칸'까지 거리(m) 리스트.
    8방향 chamfer 거리 변환 (두 번 훑기)."""
    w, h, res, data = grid['w'], grid['h'], grid['res'], grid['data']
    INF = 1e9
    d = [0.0 if (v != 0) else INF for v in data]      # 0=free, 나머지(장애물·미확인)=거리 0
    a, b = 1.0, math.sqrt(2.0)
    for r in range(h):
        for c in range(w):
            i = r * w + c
            if d[i] == 0.0:
                continue
            best = d[i]
            if c > 0: best = min(best, d[i - 1] + a)
            if r > 0:
                best = min(best, d[i - w] + a)
                if c > 0: best = min(best, d[i - w - 1] + b)
                if c < w - 1: best = min(best, d[i - w + 1] + b)
            d[i] = best
    for r in range(h - 1, -1, -1):
        for c in range(w - 1, -1, -1):
            i = r * w + c
            if d[i] == 0.0:
                continue
            best = d[i]
            if c < w - 1: best = min(best, d[i + 1] + a)
            if r < h - 1:
                best = min(best, d[i + w] + a)
                if c < w - 1: best = min(best, d[i + w + 1] + b)
                if c > 0: best = min(best, d[i + w - 1] + b)
            d[i] = best
    return [v * res for v in d]


def snap_point(grid, clear, x, y, need=CLEARANCE, radius=SNAP_RADIUS):
    """(x,y)가 안전(벽에서 need 이상)하면 그대로, 아니면 radius 안의 가장 가까운 안전 지점. 없으면 None."""
    w, h, res, ox, oy = grid['w'], grid['h'], grid['res'], grid['ox'], grid['oy']
    c0, r0 = int((x - ox) / res), int((y - oy) / res)
    def ok(c, r):
        return 0 <= c < w and 0 <= r < h and clear[r * w + c] >= need
    if ok(c0, r0):
        return x, y, False
    k = int(radius / res)
    best = None
    for r in range(r0 - k, r0 + k + 1):
        for c in range(c0 - k, c0 + k + 1):
            if ok(c, r):
                dd = (c - c0) ** 2 + (r - r0) ** 2
                if dd <= k * k and (best is None or dd < best[0]):
                    best = (dd, c, r)
    if best is None:
        return None
    return ox + (best[1] + 0.5) * res, oy + (best[2] + 0.5) * res, True


# ------------------------------------------------------------------ 관제 로직 (ROS 와 분리 → 따로 시험 가능)
class Fleet:
    """io 가 제공해야 하는 것: pose(name)->(x,y,yaw)|None, nav(name, (x,y,yaw), done_cb(ok:bool)),
    cancel(name), plan(name, (x,y,yaw))->[(x,y),...]|None, set_initial(name, (x,y,yaw))"""

    def __init__(self, io, log):
        self.io = io
        self.log = log
        self.lock = threading.RLock()
        self.r = {n: dict(state='idle', kind=None, goal=None, seq=0, start=None, msg='',
                          pending_call=False, wait_leader=None, paused_since=None, why=None) for n in ROBOTS}
        self.call_point = None   # (x, y, yaw)
        self.queue_point = None
        self.dest_point = None
        self.link_hold = False        # 통신 문제로 전체 일시정지 중
        self.fresh_since = time.time()
        self.pause_dist = PAUSE_DIST
        self.job = None               # 작업자 호출 정보 (바구니 수 등)

    # ---------- 통신 상태 ----------
    def _link(self, n):
        """(age, lag): age = 마지막 odom TF 도착 후 경과(s), lag = 위치가 실제보다 늦은 정도 추정(s)."""
        f = getattr(self.io, 'link', None)
        return f(n) if f else (0.0, 0.0)

    def _stale(self):
        return [n for n in ROBOTS if self._link(n)[0] > STALE_SEC]

    # ---------- 내부 ----------
    def _go(self, n, kind, goal):
        R = self.r[n]
        R['seq'] += 1
        seq = R['seq']
        R.update(state=KIND_STATE[kind], kind=kind, goal=goal, start=self.io.pose(n), paused_since=None, why=None)
        self.log(f'{n} → {kind} ({goal[0]:.2f}, {goal[1]:.2f})')

        def done(ok, n=n, seq=seq, kind=kind):
            with self.lock:
                R2 = self.r[n]
                if R2['seq'] != seq or R2['state'] == 'paused':
                    return                      # 이미 새 목표/일시정지로 바뀐 결과는 무시
                if kind == 'dest':
                    self.dest_point = None
                if ok:
                    R2['state'] = ARRIVED[kind]
                    R2['kind'] = None if ARRIVED[kind] == 'idle' else kind
                    self.log(f'{n} 도착: {ARRIVED[kind]}')
                else:
                    R2['state'] = 'failed'
                    self.log(f'{n} 실패({kind}) — 경로 없음/취소. 지도에서 다시 지정하세요')
                self._cleanup_call()
        self.io.nav(n, goal, done)

    def _cleanup_call(self):
        engaged = [n for n, R in self.r.items()
                   if R['state'] in ('to_call', 'to_queue', 'at_call', 'at_queue') or R['pending_call']
                   or R['wait_leader']]
        if not engaged:
            self.call_point = None
            self.queue_point = None

    def _safe(self, x, y):
        """클릭 위치 검사·보정. (x, y, 메시지) 또는 (None, None, 오류메시지)"""
        grid, clear = getattr(self.io, 'grid', None), getattr(self.io, 'clear', None)
        if not grid or not clear:
            return x, y, ''
        s = snap_point(grid, clear, x, y)
        if s is None:
            return None, None, '주행 영역(흰색) 안, 벽에서 0.5 m 이상 떨어진 곳을 클릭하세요'
        if s[2]:
            self.log(f'선택 위치가 벽에 너무 가까워 ({x:.2f}, {y:.2f}) → ({s[0]:.2f}, {s[1]:.2f}) 로 옮김')
            return s[0], s[1], ' (벽에서 먼 곳으로 위치 보정)'
        return x, y, ''

    def _available(self):
        return [n for n, R in self.r.items() if R['state'] in ('idle', 'failed', 'at_wait') and self.io.pose(n)]

    # ---------- 정해진 동작(미션): nav = Nav2 로 직진 구간, turn = 제자리 회전(cmd_vel 직접) ----------
    def _start_mission(self, n):
        R = self.r[n]
        R.update(mi=0, wait_leader=None, start=self.io.pose(n), paused_since=None, why=None)
        self._run_step(n)

    def _run_step(self, n):
        R = self.r[n]
        R['seq'] += 1
        seq = R['seq']
        R['state'] = KIND_STATE[R['kind']]
        op, arg = R['mission'][R['mi']]
        tag = f"{R['mi'] + 1}/{len(R['mission'])}"

        def done(ok, n=n, seq=seq):
            with self.lock:
                R2 = self.r[n]
                if R2['seq'] != seq or R2['state'] == 'paused':
                    return
                if not ok:
                    R2['state'] = 'failed'
                    self.log(f'{n} 실패 ({tag} {op}) — 로봇 주변 확인 후 [정지] → 다시 명령')
                    return
                if op == 'nav':
                    p = self.io.pose(n)
                    if p:
                        ex, ey = p[0] - arg[0], p[1] - arg[1]
                        err = math.hypot(ex, ey)
                        self.log(f'{n} [{tag}] 멈춘 위치 오차 {err * 100:.0f} cm (x {ex * 100:+.0f}, y {ey * 100:+.0f})')
                        nxt = R2['mi'] + 1
                        turn_next = nxt < len(R2['mission']) and R2['mission'][nxt][0] == 'turn'
                        along = ex * -math.cos(p[2]) + ey * -math.sin(p[2])   # +: 덜 감, -: 지나침
                        side = abs(-ex * math.sin(p[2]) + ey * math.cos(p[2]))
                        if turn_next and side > 0.10:
                            self.log(f'⚠ {n} 회전 지점에서 옆으로 {side * 100:.0f} cm 벗어남 (회전 때 벽 확인)')
                        if turn_next and abs(along) > STOP_TOL and not R2.get('fixed'):
                            R2['fixed'] = True
                            self.log(f'{n} [{tag}] {"덜 감" if along > 0 else "지나침"} {abs(along) * 100:.0f} cm → '
                                     f'{"직진" if along > 0 else "후진"}으로 바로잡음')
                            R2['seq'] += 1
                            seq2 = R2['seq']
                            self.io.straight(n, (arg[0], arg[1]), lambda ok, n=n, seq2=seq2: self._fixed(n, seq2, ok))
                            return
                R2['fixed'] = False
                R2['mi'] += 1
                if R2['mi'] >= len(R2['mission']):
                    R2['state'] = ARRIVED[R2['kind']]
                    self.log(f'{n} 도착: {R2["state"]}')
                    R2['mission'] = None
                else:
                    self._run_step(n)
        if op == 'nav':
            R['goal'] = arg
            self.log(f'{n} [{tag}] 이동 ({arg[0]:.2f}, {arg[1]:.2f})')
            self.io.nav(n, arg, done)
        elif op == 'line':
            R['goal'] = arg
            self.log(f'{n} [{tag}] 정해진 직진 → ({arg[0]:.2f}, {arg[1]:.2f})')
            self.io.line(n, arg, done)
        else:
            self.log(f'{n} [{tag}] 제자리 회전 → {math.degrees(arg):.0f}°')
            self.io.turn(n, arg, done)

    def _fixed(self, n, seq, ok):
        with self.lock:
            R = self.r[n]
            if R['seq'] != seq or R['state'] == 'paused':
                return
            p = self.io.pose(n)
            if p and R.get('goal'):
                self.log(f'{n} 바로잡은 뒤 오차 {math.hypot(p[0] - R["goal"][0], p[1] - R["goal"][1]) * 100:.0f} cm')
            R['fixed'] = False
            R['mi'] += 1
            self._run_step(n)

    def _resume(self, n):
        R = self.r[n]
        if R.get('mission'):
            self.log(f'{n} 재개 ({R["mi"] + 1}/{len(R["mission"])})')
            self._run_step(n)
        else:
            self._go(n, R['kind'], R['goal'])

    def _missions(self, kind, order, build, trigger, label):
        busy = [n for n in order if self.r[n]['state'] in MOVING + ('hold', 'paused')]
        if busy:
            return False, f'이동 중인 로봇이 있어요 ({", ".join(busy)}). [정지] 후 다시 하세요'
        nopose = [n for n in order if not self.io.pose(n)]
        if nopose:
            return False, f'위치를 모르는 로봇이 있어요 ({", ".join(nopose)}). [초기 위치 설정]을 먼저 하세요'
        prev = None
        for n in order:
            R = self.r[n]
            R.update(kind=kind, mission=build(n), mi=0, pending_call=False, trigger=trigger, why=None)
            if prev is None:
                self._start_mission(n)
            else:
                R.update(state='hold', wait_leader=prev)
                self.log(f'{n} {label} 대기 — 앞 로봇 {prev} 가 문을 지나면 출발')
            prev = n
        self.call_point = self.queue_point = self.dest_point = None
        return True, ' → '.join(order) + f' 순서로 {label}'

    def _sequence(self, kind, goals, order, label):
        """order 순서대로 한 대씩: 첫 로봇 바로 출발, 나머지는 앞 로봇이 SEQ_GAP 나가면 출발."""
        busy = [n for n in order if self.r[n]['state'] in MOVING + ('hold', 'paused')]
        if busy:
            return False, f'이동 중인 로봇이 있어요 ({", ".join(busy)}). [정지] 후 다시 하세요'
        nopose = [n for n in order if not self.io.pose(n)]
        if nopose:
            return False, f'위치를 모르는 로봇이 있어요 ({", ".join(nopose)}). [초기 위치 설정]을 먼저 하세요'
        prev = None
        for n in order:
            R = self.r[n]
            R.update(pending_call=False)
            if prev is None:
                R.update(wait_leader=None, gap=None)
                self._go(n, kind, goals[n])
            else:
                R.update(state='hold', kind=kind, goal=goals[n], wait_leader=prev, gap=SEQ_GAP, why=None)
                self.log(f'{n} {label} 대기 — {prev} 가 {SEQ_GAP} m 나가면 출발')
            prev = n
        self.call_point = self.queue_point = self.dest_point = None
        return True, ' → '.join(order) + f' 순서로 {label}'

    # ---------- 작업자 앱: 호출 · 보내기 (D1 = CALL_ROBOT) ----------
    def worker_call(self, baskets=1):
        with self.lock:
            n = CALL_ROBOT
            if n not in self.r:
                return False, f'{n} 를 관제하지 않아요 (fleet_manager 실행 시 이름 확인)'
            if self._link_block():
                return False, self._link_block()
            R = self.r[n]
            if R['state'] in ('to_call', 'at_call'):
                return False, '이미 호출한 운반로봇이 있어요'
            if R['state'] != 'at_wait':
                return False, f'D1 이 대기장소에 없어요 (지금: {R["state"]}). 관리자 화면에서 [배정 전송]을 먼저 하세요'
            R.update(kind='wcall', mission=mission_call(n), mi=0, trigger=None, pending_call=False, why=None)
            self.job = dict(baskets=int(baskets), called=time.time(), robot=n)
            self.log(f'작업자 호출: 바구니 {baskets}개 → {n}(D1) 호출 위치로')
            self._start_mission(n)
            return True, f'D1 호출 · 바구니 {baskets}개'

    def worker_send(self, dest='sort'):
        with self.lock:
            n = CALL_ROBOT
            if n not in self.r:
                return False, f'{n} 를 관제하지 않아요'
            if dest != 'sort':
                return False, '지금은 선별장으로 보내기만 할 수 있어요'
            if self._link_block():
                return False, self._link_block()
            R = self.r[n]
            if R['state'] != 'at_call':
                return False, '내 앞에 도착한 로봇이 없어요'
            R.update(kind='sort', mission=mission_sort(n), mi=0, trigger=None, why=None)
            self.log(f'작업자 보내기: {n}(D1) → 선별장')
            self._start_mission(n)
            return True, 'D1 선별장으로 출발'

    def worker_cancel(self):
        with self.lock:
            n = CALL_ROBOT
            if n not in self.r:
                return False, '관제 대상 아님'
            R = self.r[n]
            R['seq'] += 1
            self.io.cancel(n)
            R.update(state='idle', kind=None, goal=None, mission=None, wait_leader=None, why=None)
            self.log(f'작업자 호출 취소: {n} 정지 (그 자리에 멈춤)')
            return True, '호출 취소 · D1 정지'

    def assign(self):
        """작업 배정: 출발 위치 → 대기장소. 안쪽 자리(robot1) 먼저."""
        with self.lock:
            if self._link_block():
                return False, self._link_block()
            trig = lambda L: (self.io.pose(L) or (9, 9))[0] < NEXT_AFTER_X or self.r[L]['state'] == 'at_wait'
            return self._missions('wait', [n for n in WAIT_ORDER if n in ROBOTS], mission_in, trig, '대기장소로 이동')

    def _link_block(self):
        if self.link_hold or self._stale():
            return '통신(위치 수신) 불안정으로 정지 중이에요. 상태표의 통신 칸이 정상이 되면 다시 시도하세요'
        return None

    # ---------- 명령 ----------
    def call(self, x, y, count):
        with self.lock:
            if self.call_point is not None:
                return False, '이미 진행 중인 호출이 있어요. 도착 로봇을 보내거나 [복귀] 후 다시 호출하세요'
            if count > len(ROBOTS):
                return False, f'지금은 {len(ROBOTS)}대만 관제 중이에요 ({", ".join(ROBOTS)})'
            if self._link_block():
                return False, self._link_block()
            x, y, note = self._safe(x, y)
            if x is None:
                return False, note
            avail = self._available()
            if len(avail) < count:
                return False, f'대기 중인 로봇이 {len(avail)}대뿐이에요 ({count}대 필요)'
            target = (x, y, 0.0)
            plans = {n: self.io.plan(n, target) for n in avail}
            lengths = {n: (path_length(plans[n]) if plans[n] else dist(self.io.pose(n), target) * 1.5)
                       for n in avail}
            order = sorted(avail, key=lambda n: lengths[n])
            leader = order[0]
            yaw = end_yaw(plans[leader], self.io.pose(leader), target)
            self.call_point = (x, y, yaw)
            self.log('호출 위치 ({:.2f}, {:.2f}), 거리: {}'.format(
                x, y, ', '.join(f'{n} {lengths[n]:.1f}m' for n in order)))
            self._go(leader, 'call', self.call_point)
            if count == 2:
                follower = order[1]
                q = point_back_along(plans[follower], QUEUE_GAP) if plans[follower] else None
                if q is None:   # 경로 계획 실패 → 호출 위치에서 뒤 로봇 쪽으로 직선
                    fp = self.io.pose(follower)
                    d = dist(fp, target) or 1.0
                    q = (x + (fp[0] - x) / d * QUEUE_GAP, y + (fp[1] - y) / d * QUEUE_GAP,
                         math.atan2(y - fp[1], x - fp[0]))
                self.queue_point = q
                F = self.r[follower]
                F.update(state='hold', kind='queue', goal=q, wait_leader=leader, msg='앞 로봇 출발 대기')
                self.log(f'{follower} 대기 지점 ({q[0]:.2f}, {q[1]:.2f}) — {leader} 가 {FOLLOW_START} m 나가면 출발')
            return True, f'{leader} 호출' + (f', {order[1]} 뒤에서 대기' if count == 2 else '') + note

    def send(self, x, y):
        with self.lock:
            leader = next((n for n, R in self.r.items() if R['state'] == 'at_call'), None)
            if leader is None:
                return False, '호출 위치에 도착한 로봇이 없어요'
            if self._link_block():
                return False, self._link_block()
            x, y, note = self._safe(x, y)
            if x is None:
                return False, note
            src = self.io.pose(leader) or self.call_point
            yaw = math.atan2(y - src[1], x - src[0])
            self.dest_point = (x, y, yaw)
            self._go(leader, 'dest', self.dest_point)
            follower = next((n for n, R in self.r.items()
                             if n != leader and (R['state'] in ('at_queue', 'to_queue', 'hold')
                                                 or (R['state'] == 'paused' and R['kind'] == 'queue'))), None)
            if follower:
                self.r[follower]['pending_call'] = True
                self.r[follower]['wait_leader'] = leader
                self.log(f'{follower}: {leader} 가 비켜나면 호출 위치로 전진')
            return True, f'{leader} 목적지로 출발' + note

    def home(self, names=None):
        with self.lock:
            if self._link_block():
                return False, self._link_block()
            # 문 쪽에 가까운 로봇부터 (대기장소에서는 robot2 → robot1)
            order = [n for n in reversed(WAIT_ORDER) if n in (names or ROBOTS)]
            # 12-15: 앞 로봇(robot2)이 출발 위치 옆으로 옮기는 동안 robot1 이 올라오면 겹침 → 앞 로봇이 도착(idle)하면 출발
            trig = lambda L: self.r[L]['state'] == 'idle'
            return self._missions('home', order, mission_out, trig, '출발 위치로 복귀')

    def stop(self):
        with self.lock:
            for n, R in self.r.items():
                R['seq'] += 1
                self.io.cancel(n)
                R.update(state='idle', kind=None, goal=None, pending_call=False, wait_leader=None, why=None, gap=None, mission=None)
            self.call_point = self.queue_point = self.dest_point = None
            self.link_hold = False
            self.log('모두 정지')
            return True, '모두 정지'

    def init_poses(self):
        with self.lock:
            for n in ROBOTS:          # 로봇을 손으로 출발 위치에 놓았다는 뜻 → 진행 중이던 일은 모두 취소
                R = self.r[n]
                R['seq'] += 1
                self.io.cancel(n)
                R.update(state='idle', kind=None, goal=None, pending_call=False, wait_leader=None, why=None, gap=None, mission=None)
                self.io.set_initial(n, HOMES[n])
            self.call_point = self.queue_point = self.dest_point = None
            self.log('초기 위치 설정 (AMCL initialpose): ' + ', '.join(ROBOTS))
            return True, '초기 위치 설정'

    # ---------- 주기 처리 (5 Hz) ----------
    def tick(self):
        with self.lock:
            P = {n: self.io.pose(n) for n in ROBOTS}
            now = time.time()
            L = {n: self._link(n) for n in ROBOTS}
            stale = [n for n in ROBOTS if L[n][0] > STALE_SEC]

            # ---- 통신 감시: 한 대라도 위치가 안 들어오면 움직이는 로봇 모두 정지 ----
            if stale:
                self.fresh_since = now
                moving = [n for n, R in self.r.items() if R['state'] in MOVING]
                if not moving and not self.link_hold:
                    return                               # 멈춰 있으면 정지시킬 것 없음 (명령만 막힘, 기록 안 남김)
                if not self.link_hold:
                    self.link_hold = True
                    self.log('⚠ 통신 감시: ' + ', '.join(f'{n} 위치 {L[n][0]:.1f}s 수신 없음' for n in stale)
                             + ' → 이동 중인 로봇 모두 일시정지')
                for n, R in self.r.items():
                    if R['state'] in MOVING:
                        self._pause(n, None, 'link')
                return                                   # 위치를 모르는 동안 다른 전이(출발/전진)도 하지 않음
            if self.link_hold:
                if now - self.fresh_since < FRESH_SEC:
                    return
                self.link_hold = False
                self.log('통신 정상화 → 재개')
                for n, R in self.r.items():
                    if R['state'] == 'paused' and R['why'] == 'link':
                        self._resume(n)

            # ---- 지연에 따른 멈춤 거리 ----
            lag_sum = sum(min(L[n][1] + L[n][0], LAG_MAX) for n in ROBOTS)
            self.pause_dist = min(PAUSE_DIST + V_MAX * lag_sum, PAUSE_MAX)
            resume_dist = self.pause_dist + (RESUME_DIST - PAUSE_DIST)

            for n, R in self.r.items():
                Ln = R.get('wait_leader')
                LP = P.get(Ln) if Ln else None
                # 2대 호출: 앞 로봇이 FOLLOW_START 만큼 나가면 뒤 로봇 출발
                # 배정·복귀(미션): 앞 로봇이 문을 지나면 다음 로봇 출발
                if R['state'] == 'hold' and Ln and R.get('mission'):
                    if self.r[Ln]['state'] == 'failed':
                        R.update(state='idle', kind=None, goal=None, wait_leader=None, mission=None)
                        self.log(f'{n}: 앞 로봇 {Ln} 실패 → 출발 취소 (상황 확인 후 다시 명령)')
                        continue
                    if R['trigger'](Ln):
                        self._start_mission(n)
                    continue
                if R['state'] == 'hold' and Ln:
                    lr = self.r[Ln]
                    if lr['state'] == 'failed':
                        R.update(state='idle', kind=None, goal=None, wait_leader=None, gap=None)
                        self.log(f'{n}: 앞 로봇 {Ln} 실패 → 출발 취소 (상황 확인 후 다시 명령)')
                        continue
                    moved = dist(LP, lr['start']) if (LP and lr['start']) else 0.0
                    gap = R.get('gap') or FOLLOW_START
                    if moved >= gap or lr['state'] in ('at_call', 'at_wait', 'idle'):
                        R['wait_leader'] = None
                        self._go(n, R['kind'], R['goal'])
                # 보내기 후: 앞 로봇이 호출 위치·대기 로봇에서 충분히 멀어지면 호출 위치로 전진
                if R['pending_call'] and self.call_point and LP and P[n]:
                    if dist(LP, self.call_point) > CLEAR_CALL and dist(LP, P[n]) > CLEAR_FOLLOWER:
                        R.update(pending_call=False, wait_leader=None)
                        self._go(n, 'call', self.call_point)
            # ---- 접근 감시 (2대 관제일 때만) ----
            if len(ROBOTS) >= 2:
                a, b = ROBOTS[0], ROBOTS[1]
                if P[a] and P[b]:
                    d = dist(P[a], P[b])
                    ra, rb = self.r[a], self.r[b]
                    if ra['state'] in MOVING and rb['state'] in MOVING and d < self.pause_dist:
                        low = a if PRIORITY[ra['state']] < PRIORITY[rb['state']] else b
                        if PRIORITY[ra['state']] == PRIORITY[rb['state']]:
                            low = b
                        self._pause(low, d, 'near')
                    for n, other in ((a, b), (b, a)):
                        Rn = self.r[n]
                        if Rn['state'] == 'paused':
                            other_moving = self.r[other]['state'] in MOVING
                            long_pause = Rn['paused_since'] and now - Rn['paused_since'] > 3.0 and not other_moving
                            if d > resume_dist or long_pause:
                                self.log(f'{n} 재개 (거리 {d:.2f} m)')
                                self._resume(n)
            self._cleanup_call()

    def _pause(self, n, d, why='near'):
        R = self.r[n]
        if R['state'] == 'paused':
            if why == 'link':
                R['why'] = 'link'
            return
        R['seq'] += 1
        self.io.cancel(n)
        R.update(state='paused', paused_since=time.time(), why=why)
        if why == 'near':
            self.log(f'⚠ {n} 일시정지: 두 로봇 거리 {d:.2f} m (멈춤 거리 {self.pause_dist:.2f} m)')
        else:
            self.log(f'⚠ {n} 일시정지: 통신(위치) 불확실')

    def snapshot(self):
        with self.lock:
            out = {}
            for n, R in self.r.items():
                p = self.io.pose(n)
                age, lag = self._link(n)
                out[n] = dict(state=R['state'], kind=R['kind'], goal=R['goal'], why=R['why'],
                              pose=p, home=HOMES[n], wait=WAITS.get(n), pending_call=R['pending_call'],
                              step=(f"{R.get('mi', 0) + 1}/{len(R['mission'])}" if R.get('mission') else None),
                              age=round(age, 2), lag=round(lag, 2))
            return dict(robots=out, call=self.call_point, queue=self.queue_point, dest=self.dest_point,
                        link_hold=self.link_hold, pause_dist=round(self.pause_dist, 2),
                        job=self.job, call_robot=CALL_ROBOT, call_pt=CALL_PT, sort_pt=SORT_PT)


# ------------------------------------------------------------------ ROS 연결
def ros_main():
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
    from rclpy.time import Time
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateToPose, ComputePathToPose
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def pose_msg(node, p):
        # stamp 를 0 으로 둠 = '가장 최근 TF 사용'. PC 시각(now)을 넣으면 로봇 TF 가 Wi-Fi·시계 차이로
        # 1~2 초 늦을 때 Nav2 가 'Transform data too old' 로 목표를 버림 (12-02 실패 원인)
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        return m

    class Io(Node):
        def __init__(self):
            super().__init__('fleet_manager')
            self.cb = ReentrantCallbackGroup()
            self.logs = deque(maxlen=60)
            # BEST_EFFORT: Wi-Fi 에서 패킷 하나가 빠지면 RELIABLE 은 재전송될 때까지 뒤 메시지를 모두 붙잡아
            #   1~3 s 씩 TF 가 끊겼다 몰려 들어옴. 위치는 최신 값만 중요하므로 빠진 건 버리고 다음 걸 바로 받음.
            tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            st_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
            self.buf, self.navc, self.planc, self.init_pub, self.gh, self.cmd_pub = {}, {}, {}, {}, {}, {}
            # 통신 감시: 로봇이 보내는 odom→base TF 의 PC 도착 시각(monotonic)과 지연(PC 시각 - stamp) 추정
            self.rx = {n: None for n in ROBOTS}
            self.lag = {n: 0.0 for n in ROBOTS}
            self.t0 = time.monotonic()
            for n in ROBOTS:
                b = Buffer(cache_time=Duration(seconds=10.0))
                self.buf[n] = b
                self.create_subscription(TFMessage, f'/{n}/tf', lambda m, n=n, b=b: self._on_tf(n, b, m), tf_qos, callback_group=self.cb)
                self.create_subscription(TFMessage, f'/{n}/tf_static', lambda m, b=b: [b.set_transform_static(t, 'f') for t in m.transforms], st_qos, callback_group=self.cb)
                self.navc[n] = ActionClient(self, NavigateToPose, f'/{n}/navigate_to_pose', callback_group=self.cb)
                self.planc[n] = ActionClient(self, ComputePathToPose, f'/{n}/compute_path_to_pose', callback_group=self.cb)
                self.init_pub[n] = self.create_publisher(PoseWithCovarianceStamped, f'/{n}/initialpose', 10)
                self.cmd_pub[n] = self.create_publisher(Twist, f'/{n}/cmd_vel', 10)
            self.turns = {}      # 제자리 회전 중인 로봇: {name: dict(yaw, cb, t0)}
            self.scan = {}       # 직진 안전 정지용: 로봇 기준 라이다 점 [(x, y)], 받은 시각
            scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            for n in ROBOTS:
                self.create_subscription(LaserScan, f'/{n}/scan_filtered', lambda m, n=n: self._on_scan(n, m),
                                         scan_qos, callback_group=self.cb)
            self.create_timer(0.05, self._turn_tick, callback_group=self.cb)
            self.map_json = None
            self.grid, self.clear = None, None
            # 12-15: AMCL 은 /robotN/map(실제 벽 지도), 주행 영역은 /robotN/map_nav(가상벽 지도). map_nav 가 있으면 그걸 씀
            self.map_src = None
            self.create_subscription(OccupancyGrid, f'/{ROBOTS[0]}/map_nav', lambda m: self._on_map(m, 'map_nav'), map_qos, callback_group=self.cb)
            self.create_subscription(OccupancyGrid, f'/{ROBOTS[0]}/map', lambda m: self._on_map(m, 'map'), map_qos, callback_group=self.cb)

        def _on_tf(self, n, b, m):
            mono, wall = time.monotonic(), time.time()
            for t in m.transforms:
                b.set_transform(t, 'f')
                # map→odom 은 PC 의 AMCL 이 보내므로 제외. 로봇 bringup 이 보내는 odom→base_* 만 센다
                if t.header.frame_id.split('/')[-1] == 'odom' and 'base' in t.child_frame_id:
                    self.rx[n] = mono
                    st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                    d = min(max(wall - st, 0.0), LAG_MAX)
                    self.lag[n] = 0.8 * self.lag[n] + 0.2 * d

        def _on_scan(self, n, m):
            try:
                tf = self.buf[n].lookup_transform('base_link', m.header.frame_id, Time())
            except Exception:  # noqa: BLE001
                return
            tx, ty, tyaw = tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            pts = []
            for i, r in enumerate(m.ranges):
                if not (m.range_min < r < min(m.range_max, 1.5)):
                    continue
                a = m.angle_min + i * m.angle_increment
                lx, ly = r * math.cos(a), r * math.sin(a)
                pts.append((tx + c * lx - s_ * ly, ty + s_ * lx + c * ly))
            self.scan[n] = (pts, time.monotonic())

        def blocked_ahead(self, n, forward=True):
            """직진 방향 앞(또는 뒤) SAFE_AHEAD 안, 몸 폭(+5 cm) 안에 라이다 점이 있으면 True. 라이다가 1초 넘게 없으면 True"""
            sc = self.scan.get(n)
            if not sc or time.monotonic() - sc[1] > 1.0:
                return True
            w = HALF_WIDTH + 0.05
            if forward:
                x0, x1 = AXLE_TO_FRONT, AXLE_TO_FRONT + SAFE_AHEAD
            else:
                x0, x1 = -AXLE_TO_REAR - SAFE_AHEAD, -AXLE_TO_REAR
            return any(x0 < x < x1 and abs(y) < w for x, y in sc[0])

        def link(self, n):
            if self.rx[n] is None:                 # 아직 한 번도 못 받음: 시작 직후 10 s 는 봐줌
                age = time.monotonic() - self.t0
                return (0.0 if age < 10.0 else age), 0.0
            return time.monotonic() - self.rx[n], self.lag[n]

        def log(self, s):
            self.get_logger().info(s)
            self.logs.appendleft(time.strftime('%H:%M:%S ') + s)

        def _on_map(self, m, src='map'):
            if src == 'map' and self.map_src == 'map_nav':
                return
            self.map_src = src
            i = m.info
            self.grid = dict(w=i.width, h=i.height, res=i.resolution,
                             ox=i.origin.position.x, oy=i.origin.position.y, data=list(m.data))
            self.clear = build_clearance(self.grid)
            self.map_json = json.dumps(dict(self.grid, safe=[1 if v >= CLEARANCE else 0 for v in self.clear]))
            self.log(f'지도 수신({src}) {i.width}x{i.height} (벽 여유 계산 완료)')

        # ---- Fleet io ----
        def pose(self, n):
            b = self.buf[n]
            try:
                mo = b.lookup_transform('map', 'odom', Time())
                ob = b.lookup_transform('odom', 'base_link', Time())
            except Exception:  # noqa: BLE001
                return None
            ax, ay, aa = mo.transform.translation.x, mo.transform.translation.y, yaw_of(mo.transform.rotation)
            bx, by, ba = ob.transform.translation.x, ob.transform.translation.y, yaw_of(ob.transform.rotation)
            c, s = math.cos(aa), math.sin(aa)
            return (ax + c * bx - s * by, ay + s * bx + c * by, math.atan2(math.sin(aa + ba), math.cos(aa + ba)))

        def nav(self, n, p, done_cb):
            cl = self.navc[n]
            if not cl.wait_for_server(timeout_sec=2.0):
                self.log(f'{n}: navigate_to_pose 서버 없음 (Nav2 실행 확인)')
                done_cb(False)
                return
            g = NavigateToPose.Goal()
            g.pose = pose_msg(self, p)
            fut = cl.send_goal_async(g)

            def on_goal(f, n=n):
                gh = f.result()
                if not gh.accepted:
                    done_cb(False)
                    return
                self.gh[n] = gh
                gh.get_result_async().add_done_callback(
                    lambda rf: done_cb(rf.result().status == GoalStatus.STATUS_SUCCEEDED))
            fut.add_done_callback(on_goal)

        def cancel(self, n):
            gh = self.gh.pop(n, None)
            if gh is not None:
                gh.cancel_goal_async()
            if self.turns.pop(n, None) is not None:
                self.cmd_pub[n].publish(Twist())

        # ---- 제자리 회전: Nav2 를 거치지 않고 cmd_vel 로 직접 (바퀴축 중심 회전, 정해진 지점에서만 사용) ----
        def turn(self, n, yaw, done_cb):
            self.turns[n] = dict(yaw=yaw, cb=done_cb, t0=time.monotonic())

        def line(self, n, end, done_cb):
            """end = (x, y, heading): heading 방향 직선(end 를 지남)을 따라 end 까지 직진. 옆 오차·방향 오차를 같이 보정"""
            self.turns[n] = dict(line=end, cb=done_cb, t0=time.monotonic())

        def straight(self, n, pt, done_cb):
            self.turns[n] = dict(pt=pt, cb=done_cb, t0=time.monotonic())

        def _turn_tick(self):
            for n, T in list(self.turns.items()):
                if 'line' in T:
                    p = self.pose(n)
                    if p is None:
                        continue
                    ex, ey, hd = T['line']
                    dx, dy = math.cos(hd), math.sin(hd)
                    remain = (ex - p[0]) * dx + (ey - p[1]) * dy          # 끝까지 남은 거리
                    e_left = -(p[0] - ex) * dy + (p[1] - ey) * dx         # 선보다 왼쪽(+) / 오른쪽(-)
                    h_err = math.atan2(math.sin(hd - p[2]), math.cos(hd - p[2]))
                    if remain < 0.02 or time.monotonic() - T['t0'] > 40.0:
                        ok = remain < 0.05
                        self.turns.pop(n, None)
                        self.cmd_pub[n].publish(Twist())
                        self.log(f'{n}: 직진 끝 — 선에서 옆 오차 {e_left * 100:+.0f} cm, 방향 오차 {math.degrees(h_err):+.0f}°')
                        T['cb'](ok)
                        continue
                    if self.blocked_ahead(n, True):
                        self.cmd_pub[n].publish(Twist())
                        if not T.get('blocked'):
                            T['blocked'] = True
                            self.log(f'⚠ {n}: 앞 {SAFE_AHEAD * 100:.0f} cm 안에 장애물(또는 라이다 없음) → 멈춰 기다림')
                        T['t0'] += 0.05          # 기다리는 동안은 시간 초과에 넣지 않음
                        continue
                    if T.get('blocked'):
                        T['blocked'] = False
                        self.log(f'{n}: 앞이 비어 직진 재개')
                    t = Twist()
                    t.linear.x = max(0.05, min(LINE_V, 0.8 * remain))
                    t.angular.z = max(-0.4, min(0.4, 1.5 * h_err - 2.5 * e_left))
                    self.cmd_pub[n].publish(t)
                    continue
                if 'pt' in T:      # 현재 방향 그대로 앞뒤로만 움직여 목표 지점에 맞춤
                    p = self.pose(n)
                    if p is None:
                        continue
                    along = (T['pt'][0] - p[0]) * math.cos(p[2]) + (T['pt'][1] - p[1]) * math.sin(p[2])
                    if abs(along) < 0.02 or time.monotonic() - T['t0'] > 15.0:
                        self.turns.pop(n, None)
                        self.cmd_pub[n].publish(Twist())
                        T['cb'](abs(along) < 0.05)
                        continue
                    if self.blocked_ahead(n, along > 0):
                        self.cmd_pub[n].publish(Twist())
                        T['t0'] += 0.05
                        continue
                    t = Twist()
                    t.linear.x = math.copysign(max(0.04, min(0.08, 0.6 * abs(along))), along)
                    self.cmd_pub[n].publish(t)
                    continue
                p = self.pose(n)
                if p is None:
                    continue
                err = math.atan2(math.sin(T['yaw'] - p[2]), math.cos(T['yaw'] - p[2]))
                if abs(err) < TURN_TOL or time.monotonic() - T['t0'] > TURN_TIMEOUT:
                    ok = abs(err) < TURN_TOL
                    self.turns.pop(n, None)
                    self.cmd_pub[n].publish(Twist())
                    if not ok:
                        self.log(f'{n}: 제자리 회전 시간 초과 (남은 각도 {math.degrees(err):.0f}°)')
                    T['cb'](ok)
                    continue
                w = max(0.15, min(TURN_W, 1.2 * abs(err)))   # 목표 가까우면 천천히 (최소 0.15 rad/s)
                t = Twist()
                t.angular.z = math.copysign(w, err)
                self.cmd_pub[n].publish(t)

        def plan(self, n, p):
            cl = self.planc[n]
            if not cl.wait_for_server(timeout_sec=1.0):
                return None
            g = ComputePathToPose.Goal()
            g.goal = pose_msg(self, p)
            g.use_start = False
            ev, box = threading.Event(), {}

            def on_goal(f):
                gh = f.result()
                if not gh.accepted:
                    ev.set()
                    return
                gh.get_result_async().add_done_callback(lambda rf: (box.update(r=rf.result()), ev.set()))
            cl.send_goal_async(g).add_done_callback(on_goal)
            if not ev.wait(3.0) or 'r' not in box or box['r'].status != GoalStatus.STATUS_SUCCEEDED:
                return None
            return [(ps.pose.position.x, ps.pose.position.y) for ps in box['r'].result.path.poses]

        def set_initial(self, n, p):
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'      # stamp 0 = 최신 TF 기준 (미래 시각 오류 방지)
            m.pose.pose = pose_msg(self, p).pose
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.05 ** 2 * 4
            cov[35] = 0.1 ** 2
            m.pose.covariance = cov
            self.init_pub[n].publish(m)

    rclpy.init()
    io = Io()
    io.log('관제 대상: ' + ', '.join(ROBOTS) + (' (1대 모드)' if len(ROBOTS) == 1 else ''))
    fleet = Fleet(io, io.log)
    io.create_timer(0.2, fleet.tick, callback_group=io.cb)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(io)
    threading.Thread(target=ex.spin, daemon=True).start()
    serve(fleet, io)


# ------------------------------------------------------------------ 웹
PAGE = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>Vic Pinky 관제</title>
<style>
body{font-family:'Malgun Gothic',sans-serif;margin:16px;background:#f4f6f8;color:#1b2430}
#wrap{display:flex;gap:16px;align-items:flex-start}
canvas{background:#9aa3ad;border-radius:8px;cursor:crosshair}
.panel{background:#fff;border-radius:8px;padding:12px 14px;min-width:330px}
button{font-size:15px;padding:8px 10px;margin:3px 2px;border:0;border-radius:6px;background:#2e3b4e;color:#fff;cursor:pointer}
button.call{background:#2a9d8f} button.send{background:#f2a516;color:#1b2430} button.stop{background:#e4572e}
table{border-collapse:collapse;width:100%;font-size:14px} td{padding:4px 6px;border-bottom:1px solid #e3e7eb}
#log{font-size:12px;height:220px;overflow:auto;background:#f4f6f8;padding:6px;border-radius:6px;white-space:pre-wrap}
.sel{font-size:14px;margin:6px 0}
</style></head><body>
<h2 style="margin:4px 0 12px">Vic Pinky 관제 (테스트)</h2>
<div id="wrap"><canvas id="cv"></canvas>
<div class="panel">
 <div class="sel">선택 위치: <b id="sel">지도를 클릭하세요</b></div>
 <div><button class="call" onclick="cmd('call',{count:1})">1대 호출</button>
      <button class="call" onclick="cmd('call',{count:2})">2대 호출</button>
      <button class="send" onclick="cmd('send',{})">도착 로봇 보내기</button></div>
 <div><button onclick="cmd('assign',{})">대기장소로 (배정)</button>
      <button onclick="cmd('home',{})">출발 위치로 복귀</button>
      <button onclick="cmd('init',{})">초기 위치 설정</button>
      <button class="stop" onclick="cmd('stop',{})">모두 정지</button></div>
 <div id="msg" style="margin:8px 0;font-weight:bold"></div>
 <div id="hold" style="display:none;background:#e4572e;color:#fff;padding:6px 8px;border-radius:6px;margin:6px 0;font-weight:bold">⚠ 통신 불안정 — 이동 중인 로봇 일시정지 (정상화되면 자동 재개)</div>
 <table id="tb"></table>
 <div style="font-size:13px;margin-top:10px;line-height:1.7">
  <b>지도 표시</b><br>
  <span style="color:#111">●</span> 선택: 마지막으로 클릭한 곳 (버튼이 이 위치를 사용)<br>
  <span style="color:#e4572e">●</span> 호출: 진행 중인 호출 위치 (호출이 끝나면 사라짐)<br>
  <span style="color:#f2a516">●</span> 대기: 2대 호출 때 두 번째 로봇이 기다리는 곳<br>
  <span style="color:#6d28d9">●</span> 목적지: 보내기 목표 (도착·실패하면 사라짐)<br>
  ▭ 점선: 각 로봇의 대기(초기) 위치 · 연한 초록 = 클릭해도 되는 안전 영역<br>
  지연: 위치 정보가 늦은 정도 (<span style="color:#2a9d8f">0.5s 미만</span> / <span style="color:#f2a516">1s 미만</span> / <span style="color:#e4572e">1s 이상·끊김</span>)
 </div>
 <h4 style="margin:12px 0 4px">기록</h4><div id="log"></div>
</div></div>
<script>
const S=4; let M=null, sel=null, st=null;
const cv=document.getElementById('cv'), cx=cv.getContext('2d'), bg=document.createElement('canvas');
const COL={robot1:'#2a9d8f',robot2:'#3d5a80'};
function w2c(x,y){return [(x-M.ox)/M.res*S,(M.h-(y-M.oy)/M.res)*S]}
function c2w(px,py){return [M.ox+px/S*M.res, M.oy+(M.h-py/S)*M.res]}
let CL=null;
async function loadMap(){const r=await fetch('/api/map'); if(r.status!=200){setTimeout(loadMap,1000);return}
 M=await r.json(); cv.width=bg.width=M.w*S; cv.height=bg.height=M.h*S; const g=bg.getContext('2d');
 const img=g.createImageData(M.w,M.h);
 for(let r=0;r<M.h;r++)for(let c=0;c<M.w;c++){const v=M.data[r*M.w+c],i=((M.h-1-r)*M.w+c)*4;
  const k=v<0?175:(v>=65?40:255); img.data[i]=img.data[i+1]=img.data[i+2]=k; img.data[i+3]=255;
  if(M.safe&&M.safe[r*M.w+c]){img.data[i]=225;img.data[i+1]=245;img.data[i+2]=228}}
 const t=document.createElement('canvas');t.width=M.w;t.height=M.h;t.getContext('2d').putImageData(img,0,0);
 g.imageSmoothingEnabled=false; g.drawImage(t,0,0,M.w*S,M.h*S)}
cv.onclick=e=>{if(!M)return;const b=cv.getBoundingClientRect();sel=c2w(e.clientX-b.left,e.clientY-b.top);
 document.getElementById('sel').textContent=`(${sel[0].toFixed(2)}, ${sel[1].toFixed(2)})`;draw()}
async function cmd(c,body){if((c=='call'||c=='send')&&!sel){msg('먼저 지도를 클릭하세요');return}
 if(sel){body.x=sel[0];body.y=sel[1]} const r=await fetch('/api/'+c,{method:'POST',body:JSON.stringify(body)});
 const j=await r.json(); msg(j.msg)}
function msg(s){document.getElementById('msg').textContent=s}
function mark(p,color,label){if(!p)return;const [x,y]=w2c(p[0],p[1]);cx.fillStyle=color;cx.beginPath();cx.arc(x,y,7,0,7);cx.fill();
 cx.font='bold 13px sans-serif';cx.fillText(label,x+9,y-8)}
function robot(n,p){if(!p)return;const [x,y]=w2c(p[0],p[1]);cx.save();cx.translate(x,y);cx.rotate(-p[2]);
 const L=0.6/M.res*S,W=0.4/M.res*S;cx.fillStyle=COL[n];cx.globalAlpha=.85;cx.fillRect(-L/2,-W/2,L,W);
 cx.globalAlpha=1;cx.fillStyle='#fff';cx.beginPath();cx.moveTo(L/2,0);cx.lineTo(L/2-10,-7);cx.lineTo(L/2-10,7);cx.fill();cx.restore();
 cx.fillStyle='#1b2430';cx.font='bold 13px sans-serif';cx.fillText(n,x+16,y+4)}
function draw(){if(!M)return;cx.drawImage(bg,0,0);if(st){for(const n in st.robots){const h=st.robots[n].home;
  const [x,y]=w2c(h[0],h[1]);cx.strokeStyle=COL[n];cx.setLineDash([4,3]);cx.strokeRect(x-8,y-12,16,24);cx.setLineDash([])}
 mark(st.call,'#e4572e','호출');mark(st.queue,'#f2a516','대기');mark(st.dest,'#6d28d9','목적지');
 for(const n in st.robots)robot(n,st.robots[n].pose)}
 if(sel)mark(sel,'#111','선택')}
const KO={idle:'대기',to_call:'호출 위치로 이동',at_call:'호출 위치 도착',hold:'출발 대기',to_queue:'대기 지점으로 이동',
 at_queue:'대기 지점 도착',to_wait:'대기장소로 이동',at_wait:'대기장소 도착',to_sort:'선별장으로 이동',at_sort:'선별장 도착',to_dest:'목적지로 이동',to_home:'출발 위치로 복귀',paused:'일시정지',failed:'실패'};
function linkTxt(R){if(R.age>1.0)return `<span style="color:#e4572e;font-weight:bold">끊김 ${R.age.toFixed(1)}s</span>`;
 const l=R.lag+R.age, c=l<0.5?'#2a9d8f':(l<1.0?'#f2a516':'#e4572e');return `<span style="color:${c}">${l.toFixed(2)}s</span>`}
async function poll(){try{const r=await fetch('/api/state');st=await r.json();
 let h='<tr><td><b>로봇</b></td><td><b>상태</b></td><td><b>위치</b></td><td><b>지연</b></td></tr>';
 for(const n in st.robots){const R=st.robots[n];h+=`<tr><td style="color:${COL[n]}"><b>${n}</b></td><td>${KO[R.state]||R.state}${R.state=='paused'?(R.why=='link'?'(통신)':'(근접)'):''}${R.pending_call?' → 곧 전진':''}</td><td>${R.pose?R.pose[0].toFixed(2)+', '+R.pose[1].toFixed(2):'위치 없음'}</td><td>${linkTxt(R)}</td></tr>`}
 h+=`<tr><td colspan="4" style="font-size:12px;color:#555">근접 멈춤 거리: ${st.pause_dist.toFixed(2)} m (지연이 크면 늘어남)</td></tr>`;
 document.getElementById('hold').style.display=st.link_hold?'block':'none';
 document.getElementById('tb').innerHTML=h;document.getElementById('log').textContent=st.log.join('\n');draw()}catch(e){}
 setTimeout(poll,500)}
loadMap();poll();
</script></body></html>"""


def serve(fleet, io):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json'):
            b = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype + '; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == '/':
                self._send(200, PAGE, 'text/html')
            elif self.path.split('?')[0] in ('/manager', '/manager.html', '/worker', '/worker.html', '/index.html'):
                name = self.path.split('?')[0].strip('/').replace('.html', '') + '.html'
                base = os.path.dirname(os.path.abspath(__file__))
                for d in (os.path.join(base, 'ui'), base):
                    fp = os.path.join(d, name)
                    if os.path.isfile(fp):
                        with open(fp, 'rb') as fh:
                            self._send(200, fh.read(), 'text/html')
                        break
                else:
                    self._send(404, f'{name} 없음: ~/multi/ui/ 에 넣어 주세요', 'text/plain')
            elif self.path == '/api/map':
                self._send(200, io.map_json) if io.map_json else self._send(503, '{}')
            elif self.path == '/api/state':
                s = fleet.snapshot()
                s['log'] = list(io.logs)
                self._send(200, json.dumps(s))
            else:
                self._send(404, '{}')

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0))
            body = json.loads(self.rfile.read(n) or b'{}')
            c = self.path.rsplit('/', 1)[-1]
            try:
                if c == 'call':
                    ok, m = fleet.call(float(body['x']), float(body['y']), int(body.get('count', 1)))
                elif c == 'send':
                    ok, m = fleet.send(float(body['x']), float(body['y']))
                elif c == 'home':
                    ok, m = fleet.home()
                elif c == 'assign':
                    ok, m = fleet.assign()
                elif c == 'worker_call':
                    ok, m = fleet.worker_call(int(body.get('baskets', 1)))
                elif c == 'worker_send':
                    ok, m = fleet.worker_send(body.get('dest', 'sort'))
                elif c == 'worker_cancel':
                    ok, m = fleet.worker_cancel()
                elif c == 'init':
                    ok, m = fleet.init_poses()
                elif c == 'stop':
                    ok, m = fleet.stop()
                else:
                    ok, m = False, 'unknown'
            except Exception as e:  # noqa: BLE001
                ok, m = False, f'오류: {e}'
            if not ok:
                io.log(m)
            self._send(200, json.dumps(dict(ok=ok, msg=m)))

    srv = ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), H)
    io.log(f'웹 UI: http://localhost:{HTTP_PORT}  ·  관리자: /manager  ·  작업자: /worker')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    ros_main()

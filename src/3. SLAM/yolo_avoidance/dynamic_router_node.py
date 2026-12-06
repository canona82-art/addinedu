"""시나리오 주행 노드

  START → WP1 → WP2 → WP3 → WP4
  - 사람 감지: 그 자리에서 멈춤 → 사람이 사라지면 같은 목표로 다시 출발
  - 의자 감지: 지금 목표로 가는 구간에 우회점(DETOURS)을 끼워 살짝 휘어서 목표로 이동
  - YOLO 신호가 끊기면: 안전을 위해 멈추고, 신호가 다시 오면 이어서 주행

실행 예
  ros2 run pinky_vision dynamic_router_node                                # START 위치로 초기화
  ros2 run pinky_vision dynamic_router_node --initial-pose 1.2 0.18 1.5708 # 위치 직접 지정 (yaw는 라디안)
  ros2 run pinky_vision dynamic_router_node --rviz-pose                    # RViz 2D Pose Estimate 대기
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# ---------------------------------------------------------------
# 좌표 설정 (1f_map_f 맵, 범위 x 0~1.86, y 0~2.36 m)
# yaw: 0도 = 맵 +x(그림 오른쪽), 90도 = 맵 +y(그림 위쪽)
# ---------------------------------------------------------------
START = ('START', 1.20, 0.18, 90)

WAYPOINTS = [
    ('WP1', 0.68, 0.70, 90),
    ('WP2', 0.22, 1.15, 0),
    ('WP3', 0.78, 1.62, 0),
    ('WP4', 1.48, 1.62, 90),
]

# 의자를 만났을 때, 그 목표로 가기 전에 들를 우회점
# (yaw=None이면 다음 점을 바라보는 방향으로 자동 계산)
DETOURS = {
    'WP4': [('VIA', 1.20, 1.40, None)],   # WP3→WP4 직선보다 약 22cm 아래(로봇 기준 오른쪽)로 휘어서 이동
}

# ---------------------------------------------------------------
# 동작 설정
# ---------------------------------------------------------------
WP_TIMEOUT = 90.0          # 구간당 제한 시간 (초, 사람/YOLO 때문에 멈춘 시간은 제외)
MAX_CONSECUTIVE_FAIL = 2   # 연속 실패 허용 횟수
PERSON_DETECT_NEEDED = 1   # 사람: 한 번만 보여도 바로 멈춤 (안전 우선, 잘못 멈춰도 3초 뒤 재출발)
CHAIR_DETECT_NEEDED = 2    # 의자: 연속 2번 보여야 우회 (경로를 바꾸는 판단이라 신중하게)
PERSON_CLEAR_SEC = 3.0     # 이 시간(초) 동안 사람이 한 번도 안 보여야 '사라짐'으로 판단
BACKUP_DIST = 0.05         # 사람 때문에 멈춘 뒤 뒤로 물러날 거리(m), 0이면 안 물러남
                           # (너무 가까우면 카메라에 사람이 잘려서 '사라짐'으로 착각하기 때문)
YOLO_TIMEOUT = 1.5         # 이 시간(초) 넘게 YOLO 메시지가 없으면 '눈이 감겼다'고 보고 멈춤
YOLO_START_WAIT = 20.0     # 출발 전 YOLO 첫 메시지를 기다리는 최대 시간(초)
LOCALIZERS = ('slam_toolbox', 'amcl')


# ===============================================================
# 공통 도구 함수
# ===============================================================
def make_pose(nav, x, y, yaw_deg=0.0):
    """(x, y, yaw[도]) → Nav2가 받는 PoseStamped (map 좌표계)"""
    yaw = math.radians(yaw_deg)
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)   # yaw → 쿼터니언 (z, w)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def fill_yaw(points):
    """yaw가 None인 점은 다음 점을 바라보는 방향으로 채운다"""
    out = []
    for i, (name, x, y, yaw) in enumerate(points):
        if yaw is None:
            nx, ny = points[i + 1][1], points[i + 1][2]
            yaw = math.degrees(math.atan2(ny - y, nx - x))
        out.append((name, x, y, yaw))
    return out


def spin_for(nav, seconds):
    """seconds 동안 콜백(토픽 수신)을 처리하며 기다린다"""
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(nav, timeout_sec=0.1)


def detect_localizer(nav, timeout=10.0):
    """실행 중인 위치 추정 노드(amcl 또는 slam_toolbox)를 찾는다"""
    end = time.time() + timeout
    while time.time() < end:
        names = nav.get_node_names()
        for name in LOCALIZERS:
            if name in names:
                return name
        rclpy.spin_once(nav, timeout_sec=0.5)
    return None


def wait_ready(nav, localizer, start_pose, use_rviz):
    """초기 위치를 정하고 Nav2가 준비될 때까지 기다린다"""
    if localizer == 'amcl':
        if not use_rviz:
            _, x, y, yaw = start_pose
            nav.setInitialPose(make_pose(nav, x, y, yaw))
            print(f'초기 위치 설정: ({x}, {y}, yaw={yaw:.0f}도)')
            spin_for(nav, 1.0)
        else:
            got = {'pose': False}

            def _on_initialpose(_msg):
                got['pose'] = True

            nav.create_subscription(
                PoseWithCovarianceStamped, '/initialpose', _on_initialpose, 10)
            print('RViz에서 [2D Pose Estimate]로 로봇 위치를 찍어주세요. 기다리는 중...')
            while not got['pose']:
                rclpy.spin_once(nav, timeout_sec=0.5)
            print('초기 위치 수신! 위치 추정 안정화 대기 (2초)')
            spin_for(nav, 2.0)
    nav.waitUntilNav2Active(localizer=localizer)


def failure_reason(nav):
    """Nav2가 돌려준 에러 코드를 문자열로 (Nav2 버전에 따라 없을 수 있음)"""
    try:
        res = nav.result_future.result().result
        code = getattr(res, 'error_code', None)
        msg = getattr(res, 'error_msg', '')
        if code is None:
            return ''
        return f' (error_code={code}{", " + msg if msg else ""})'
    except Exception:
        return ''


# ===============================================================
# YOLO 신호 상태
# ===============================================================
class Vision:
    """/yolo_detections 메시지를 받아 사람/의자/신호끊김 상태를 판단한다"""

    def __init__(self):
        self.armed = False             # True일 때만 신호를 반영 (주행 중에만)
        self.person_count = 0          # 'person_detected' 연속 횟수
        self.chair_count = 0           # 'chair_detected' 연속 횟수
        self.last_person_time = 0.0    # 마지막으로 사람을 본 시각
        self.last_msg_time = 0.0       # 마지막으로 YOLO 메시지를 받은 시각 (생존 확인용)

    def on_msg(self, msg):
        self.last_msg_time = time.time()
        if not self.armed:
            return
        if msg.data == 'person_detected':
            self.person_count += 1
            self.last_person_time = time.time()
        else:
            self.person_count = 0
        if msg.data == 'chair_detected':
            self.chair_count += 1
        else:
            self.chair_count = 0

    def reset_person(self):
        self.person_count = 0

    def reset_chair(self):
        self.chair_count = 0

    @property
    def person(self):
        return self.person_count >= PERSON_DETECT_NEEDED

    @property
    def person_gone(self):
        return time.time() - self.last_person_time >= PERSON_CLEAR_SEC

    @property
    def chair(self):
        return self.chair_count >= CHAIR_DETECT_NEEDED

    @property
    def alive(self):
        return time.time() - self.last_msg_time < YOLO_TIMEOUT


# ===============================================================
# 주행 동작
# ===============================================================
def send(nav, points):
    """점이 1개면 goToPose, 여러 개면 goThroughPoses (멈추지 않고 이어서 통과)"""
    poses = [make_pose(nav, x, y, yaw) for _, x, y, yaw in points]
    if len(poses) == 1:
        return nav.goToPose(poses[0])
    return nav.goThroughPoses(poses)


def remaining_points(nav, points):
    """goThroughPoses 진행 중 아직 안 지난 점들"""
    if len(points) == 1:
        return points
    try:
        n = int(nav.getFeedback().number_of_poses_remaining)
        if 1 <= n <= len(points):
            return points[-n:]
    except Exception:
        pass
    return points


def stop_and_wait(nav):
    """현재 주행을 취소하고 완전히 멈출 때까지 기다린다"""
    nav.cancelTask()
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)


def wait_person_gone(nav, vision):
    """사람 앞에서 멈춘 뒤: 살짝 물러나고, 사람이 PERSON_CLEAR_SEC 동안 안 보일 때까지 대기"""
    if BACKUP_DIST > 0:
        print(f'   ↩ 사람이 잘 보이도록 {BACKUP_DIST * 100:.0f}cm 뒤로 물러납니다.')
        try:
            nav.backup(backup_dist=BACKUP_DIST, backup_speed=0.05, time_allowance=5)
            while not nav.isTaskComplete():
                rclpy.spin_once(nav, timeout_sec=0.1)
        except Exception as e:
            print(f'   (후진 생략: {e})')
    vision.last_person_time = time.time()   # 멈춘 시점부터 다시 세기
    start, last_print = time.time(), 0.0
    while not (vision.person_gone and vision.alive):
        rclpy.spin_once(nav, timeout_sec=0.1)
        waited = time.time() - start
        if waited - last_print >= 3.0:
            reason = '사람이 지나가길' if vision.alive else 'YOLO 신호를'
            print(f'   ...{reason} 기다리는 중 ({waited:.0f}s)')
            last_print = waited
    vision.reset_person()


def wait_yolo_alive(nav, vision):
    """YOLO 신호가 끊긴 동안 정지해서 기다린다"""
    start, last_print = time.time(), 0.0
    while not vision.alive:
        rclpy.spin_once(nav, timeout_sec=0.1)
        waited = time.time() - start
        if waited - last_print >= 3.0:
            print(f'   ...YOLO 신호를 기다리는 중 ({waited:.0f}s) '
                  '- yolo_detector_node가 켜져 있는지 확인하세요')
            last_print = waited
    vision.reset_person()
    vision.reset_chair()


def run_leg(nav, points, vision, allow_chair):
    """한 구간 주행. 반환: 'ok' | 'fail' | 'chair'"""
    label = ' → '.join(p[0] for p in points)
    print(f'[주행] {label}  (목표 {points[-1][0]}: ({points[-1][1]}, {points[-1][2]}), '
          f'yaw {points[-1][3]:.0f}도)')
    if not send(nav, points):
        print(f'{label}: goal 거부됨')
        return 'fail'

    leg_start = time.time()
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)

        # (1) 사람 → 멈춤, 사라지면 남은 점부터 다시 출발
        if vision.person:
            points = remaining_points(nav, points)
            print(f'✋ 사람 감지! 잠시 멈춥니다. (가던 곳: {points[0][0]})')
            stop_and_wait(nav)
            paused = time.time()
            wait_person_gone(nav, vision)
            leg_start += time.time() - paused   # 멈춘 시간은 제한 시간에서 제외
            print(f'▶ 사람이 사라졌습니다. {points[0][0]}(으)로 다시 출발합니다.')
            if not send(nav, points):
                print(f'{label}: 재출발 goal 거부됨')
                return 'fail'
            continue

        # (2) YOLO 신호 끊김 → 안전 정지, 신호가 돌아오면 다시 출발
        if not vision.alive:
            points = remaining_points(nav, points)
            print('⛔ YOLO 신호가 끊겼습니다. 안전을 위해 멈춥니다.')
            stop_and_wait(nav)
            paused = time.time()
            wait_yolo_alive(nav, vision)
            leg_start += time.time() - paused
            print(f'▶ YOLO 신호 복구. {points[0][0]}(으)로 다시 출발합니다.')
            if not send(nav, points):
                print(f'{label}: 재출발 goal 거부됨')
                return 'fail'
            continue

        # (3) 의자 → 멈추고 호출한 쪽에 우회 요청
        if allow_chair and vision.chair:
            print(f'🪑 의자 감지! {points[-1][0]}(으)로 가는 경로를 바꿉니다.')
            stop_and_wait(nav)
            return 'chair'

        # (4) 제한 시간 초과
        if time.time() - leg_start > WP_TIMEOUT:
            print(f'{label}: 시간 초과로 취소')
            stop_and_wait(nav)
            break

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f'✅ {points[-1][0]} 도착')
        return 'ok'
    print(f'❌ {points[-1][0]} 도착 실패/취소 [{result.name}]{failure_reason(nav)}')
    return 'fail'


def run_scenario(nav, vision):
    """WAYPOINTS를 순서대로 주행 (의자를 만나면 그 구간만 우회)"""
    fails = 0
    for wp in WAYPOINTS:
        vision.reset_chair()
        result = run_leg(nav, [wp], vision, allow_chair=True)

        if result == 'chair':
            via = DETOURS.get(wp[0], [])
            spin_for(nav, 1.0)    # 정지 후 비용지도에 의자가 반영될 시간
            if via:
                print(f'↪ 우회점 {", ".join(v[0] for v in via)}을(를) 거쳐 {wp[0]}(으)로 갑니다.')
            else:
                print(f'↪ 정해진 우회점이 없어 {wp[0]}(으)로 경로를 다시 계산합니다.')
            # 우회 중에는 의자에 다시 반응하지 않음 (사람은 계속 멈춤)
            result = run_leg(nav, fill_yaw(via + [wp]), vision, allow_chair=False)

        if result == 'ok':
            fails = 0
        else:
            fails += 1
            if fails >= MAX_CONSECUTIVE_FAIL:
                print('⚠ 연속으로 실패해서 주행을 멈췄습니다. 점검할 것:')
                print('  1) RViz에서 라이다 점이 지도 벽과 겹치는지')
                print('  2) 목표 지점이 keepout 구역이나 벽 가까이에 있지 않은지')
                print('  3) 내비게이션 터미널의 [ERROR]/[WARN] 로그')
                break


# ===============================================================
# 진입점
# ===============================================================
def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--localizer', choices=('auto',) + LOCALIZERS, default='auto')
    parser.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW_RAD'),
                        help='초기 위치 (yaw는 라디안). 없으면 START 사용')
    parser.add_argument('--rviz-pose', action='store_true',
                        help='RViz 2D Pose Estimate로 초기 위치 설정')
    # ROS 인자(--ros-args ...)는 빼고, 모르는 옵션은 에러로 알려준다
    return parser.parse_args(remove_ros_args(sys.argv)[1:])


def main():
    args = parse_args()
    start_pose = START
    if args.initial_pose:
        x, y, yaw_rad = args.initial_pose
        start_pose = ('START', x, y, math.degrees(yaw_rad))

    # Ctrl+C를 받아도 ROS 통신을 바로 끊지 않게 해서, 끝내기 전에 주행 취소를 보낼 수 있게 한다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nav = BasicNavigator()

    vision = Vision()
    nav.create_subscription(String, '/yolo_detections', vision.on_msg, 10)

    # YOLO 추론 on/off (주행할 때만 켜서 배터리 절약)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    yolo_enable_pub = nav.create_publisher(Bool, '/yolo_enable', latched)

    def set_yolo(on):
        try:
            yolo_enable_pub.publish(Bool(data=on))
            spin_for(nav, 0.3)
        except Exception:
            pass   # 종료 중일 때는 무시

    localizer = args.localizer
    if localizer == 'auto':
        localizer = detect_localizer(nav)
        if localizer is None:
            print(f'localizer 노드({", ".join(LOCALIZERS)})를 찾지 못함 '
                  '-> 내비게이션(bringup_launch.xml)이 켜져 있는지 확인')
            rclpy.shutdown()
            return
    print(f'localizer: {localizer}')
    wait_ready(nav, localizer, start_pose, args.rviz_pose)

    try:
        set_yolo(True)
        print('YOLO 신호 확인 중...')
        end = time.time() + YOLO_START_WAIT
        while not vision.alive and time.time() < end:
            rclpy.spin_once(nav, timeout_sec=0.1)
        if not vision.alive:
            print('⛔ YOLO 신호가 없습니다. yolo_detector_node를 먼저 실행하세요.')
            return

        print('=== 시나리오 주행을 시작합니다 ===')
        vision.armed = True
        run_scenario(nav, vision)
        print('=== 모든 주행 시나리오 종료 ===')
    except KeyboardInterrupt:
        print('\n중단 요청(Ctrl+C)')
    finally:
        # Ctrl+C나 에러로 끝나도 로봇이 혼자 계속 달리지 않게 주행 취소
        vision.armed = False
        try:
            if not nav.isTaskComplete():
                nav.cancelTask()
                print('주행을 취소했습니다.')
        except Exception:
            pass
        set_yolo(False)
        print('YOLO 추론 정지 (절전)')
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""벽 따라 청소 주행 실행 노드.

wall_path.yaml(make_wall_path.py 출력)의 경로를 1 m 내외 구간으로 잘라
controller_server의 FollowPath 액션으로 '그대로' 따라가게 한다.
  - planner(NavFn)를 거치지 않으므로 벽에서 offset 만큼 떨어진 경로가 유지된다
    (NavigateToPose/NavigateThroughPoses를 쓰면 planner가 경로를 다시 만들면서
     inflation 때문에 복도 가운데로 밀려난다)
  - 출발점 = 도착점인 한 바퀴 경로를 한 번에 보내면 goal checker가 시작하자마자
    '도착'으로 판정하므로 반드시 구간으로 나눈다
  - 구간 실패 시 재시도 → 그래도 실패하면 planner(ComputePathToPose)로 구간 끝점까지
    경로를 새로 받아 FollowPath로 이동 후 계속 (장애물 회피)
    · NavigateToPose(BT)를 쓰지 않는 이유: goal checker가 2개라 BT의 FollowPath가
      'goal_checker name 없음' 오류로 실패하고 후진 등 복구 동작만 반복하기 때문

  - 주행 중에는 LED를 파란색으로 켜고(pinky_led의 /set_led 서비스), 끝나거나 중단되면 끈다
  - 마지막 복귀 구간이 '실패'로 끝나도 로봇이 출발점에서 --home-tol 이내면 복귀 완료로 본다

LED를 쓰려면 로봇에서 먼저: ros2 run pinky_led led_server

실행 (Nav2가 떠 있고 AMCL 초기 위치가 잡힌 상태에서)
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=26
  python3 cleaning_runner.py wall_path.yaml
  python3 cleaning_runner.py wall_path.yaml --loops 2 --chunk 1.0
"""
from __future__ import annotations

import argparse
import math
import sys

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node

try:                                   # LED 서비스 타입 (pinky_pro 워크스페이스를 source 해야 보임)
    from pinky_interfaces.srv import SetLed
except ImportError:
    SetLed = None


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class CleaningRunner(Node):
    def __init__(self, args):
        super().__init__('cleaning_runner')
        self.args = args
        data = yaml.safe_load(open(args.path_file, encoding='utf-8'))
        self.frame = data.get('frame_id', 'map')
        self.poses = data['poses']
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.active_goal = None
        self.pose = None                                   # AMCL 최신 위치 (x, y)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, 10)
        self.led = self.create_client(SetLed, 'set_led') if SetLed and not args.no_led else None

    # ---------- helpers ----------
    def on_pose(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def set_led(self, on):
        """on=True: 파란색 전체 켜기, False: 끄기. 서비스가 없으면 경고만 하고 주행은 계속."""
        if self.led is None:
            return
        if not self.led.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('LED 서비스(/set_led)가 없습니다. 로봇에서 ros2 run pinky_led led_server 를 실행하세요.')
            return
        req = SetLed.Request()
        if on:
            req.command, req.r, req.g, req.b = 'fill', 0, 0, 255
        else:
            req.command = 'clear'
        fut = self.led.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)

    def near_home(self):
        """현재 위치가 출발점에서 home_tol 이내인지 (마지막 구간 판정용)."""
        rclpy.spin_once(self, timeout_sec=0.5)
        if self.pose is None:
            return False
        home = self.poses[-1]
        d = math.hypot(self.pose[0] - home['x'], self.pose[1] - home['y'])
        self.get_logger().info(f'출발점까지 거리 {d * 100:.1f} cm')
        return d <= self.args.home_tol

    def make_pose(self, p):
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(p['x'])
        ps.pose.position.y = float(p['y'])
        q = yaw_to_quat(float(p['yaw']))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        return ps

    def chunks(self):
        """경로 길이 기준으로 구간 분할 (구간끼리 끝점 1개 공유)."""
        out, start, acc = [], 0, 0.0
        for i in range(1, len(self.poses)):
            a, b = self.poses[i - 1], self.poses[i]
            acc += math.hypot(b['x'] - a['x'], b['y'] - a['y'])
            if acc >= self.args.chunk and len(self.poses) - 1 - i > 3:
                out.append((start, i))
                start, acc = i, 0.0
        out.append((start, len(self.poses) - 1))
        return out

    def run_goal(self, client, goal, timeout):
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=5.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('goal이 거부되었습니다.')
            return False
        self.active_goal = handle
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=timeout)
        self.active_goal = None
        if not res.done():
            handle.cancel_goal_async()
            self.get_logger().warn('시간 초과로 goal을 취소했습니다.')
            return False
        return res.result().status == GoalStatus.STATUS_SUCCEEDED

    def resume_index(self, s, e):
        """재시도할 때 구간 처음이 아니라 '로봇이 지금 있는 곳'부터 이어서 가도록 시작 점을 고른다.
        구간 처음부터 다시 보내면 이미 지나온 점으로 되돌아갔다가 다시 오게 된다.
        U턴 맞은편 줄(약 0.28 m 떨어짐)로 잘못 붙지 않게 resume_dist 이내일 때만 사용."""
        rclpy.spin_once(self, timeout_sec=0.3)
        if self.pose is None:
            return s
        best, best_d = s, float('inf')
        for i in range(s, e):                      # 마지막 점(e)은 남겨 둔다
            d = math.hypot(self.poses[i]['x'] - self.pose[0], self.poses[i]['y'] - self.pose[1])
            if d < best_d:
                best, best_d = i, d
        if best_d > self.args.resume_dist:
            return s
        if best > s:
            self.get_logger().info(f'구간 처음(점 {s}) 대신 현재 위치 근처(점 {best})부터 이어서 갑니다.')
        return best

    def follow_chunk(self, s, e, final):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self.make_pose(p) for p in self.poses[s:e + 1]]
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.args.controller_id
        goal.goal_checker_id = self.args.final_checker if final else self.args.chunk_checker
        length = sum(math.hypot(self.poses[i + 1]['x'] - self.poses[i]['x'],
                                self.poses[i + 1]['y'] - self.poses[i]['y']) for i in range(s, e))
        return self.run_goal(self.follow, goal, timeout=30.0 + length / 0.03)

    def navigate_to(self, p, final):
        """planner로 현재 위치 → p 경로를 받아 FollowPath로 이동 (goal checker를 직접 지정)."""
        req = ComputePathToPose.Goal()
        req.goal = self.make_pose(p)
        req.use_start = False                      # 현재 로봇 위치에서 출발
        send = self.planner.send_goal_async(req)
        rclpy.spin_until_future_complete(self, send, timeout_sec=5.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('planner가 경로 요청을 거부했습니다.')
            return False
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=10.0)
        if not res.done() or res.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error('planner가 우회 경로를 찾지 못했습니다.')
            return False
        path = res.result().result.path
        if not path.poses:
            return False
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.args.controller_id
        goal.goal_checker_id = self.args.final_checker if final else self.args.chunk_checker
        return self.run_goal(self.follow, goal, timeout=120.0)

    # ---------- main ----------
    def run(self):
        if not self.follow.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('follow_path 액션 서버가 없습니다. Nav2가 실행 중인지 확인하세요.')
            return 2
        self.planner.wait_for_server(timeout_sec=5.0)
        parts = self.chunks()
        self.get_logger().info(f'경로 {len(self.poses)}점, {len(parts)}구간, {self.args.loops}회 반복')
        for loop in range(self.args.loops):
            for n, (s, e) in enumerate(parts):
                final = (loop == self.args.loops - 1) and (n == len(parts) - 1)
                self.get_logger().info(f'[{loop + 1}회차] 구간 {n + 1}/{len(parts)} (점 {s}~{e})')
                ok = False
                for attempt in range(self.args.retries + 1):
                    start = s if attempt == 0 else self.resume_index(s, e)
                    if self.follow_chunk(start, e, final):
                        ok = True
                        break
                    if attempt < self.args.retries:
                        self.get_logger().warn(f'구간 {n + 1} 실패, 재시도 {attempt + 1}/{self.args.retries}')
                if not ok and final and self.near_home():
                    self.get_logger().info('정밀 정렬은 실패했지만 출발점 근처라 복귀 완료로 처리합니다.')
                    ok = True
                if not ok:
                    target = self.poses[e]
                    self.get_logger().warn('경로 추종 실패 → planner로 구간 끝점까지 우회 이동')
                    if not self.navigate_to(target, final):
                        if final and self.near_home():
                            self.get_logger().info('출발점 근처라 복귀 완료로 처리합니다.')
                            break
                        self.get_logger().error('우회 이동도 실패했습니다. 청소를 중단합니다.')
                        return 2
        self.get_logger().info('청소 완료, 시작 위치로 복귀했습니다.')
        return 0

    def cancel(self):
        if self.active_goal is not None:
            fut = self.active_goal.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path_file')
    ap.add_argument('--chunk', type=float, default=1.0, help='구간 길이 [m] (local costmap 반경보다 작게)')
    ap.add_argument('--loops', type=int, default=1)
    ap.add_argument('--retries', type=int, default=2)
    ap.add_argument('--controller-id', default='FollowPath')
    ap.add_argument('--chunk-checker', default='chunk_goal_checker')
    ap.add_argument('--final-checker', default='general_goal_checker')
    ap.add_argument('--resume-dist', type=float, default=0.12,
                    help='재시도 때 현재 위치에서 이 거리 안의 경로 점부터 이어서 감 [m]')
    ap.add_argument('--home-tol', type=float, default=0.10, help='마지막 복귀 허용 거리 [m]')
    ap.add_argument('--no-led', action='store_true', help='LED를 켜지 않음')
    args = ap.parse_args()
    # Ctrl+C 때도 rclpy가 살아 있어야 주행 취소와 LED 끄기를 보낼 수 있다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CleaningRunner(args)
    try:
        node.set_led(True)
        code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('사용자 중단 → 주행 취소')
        node.cancel()
        code = 130
    finally:
        try:
            node.set_led(False)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()

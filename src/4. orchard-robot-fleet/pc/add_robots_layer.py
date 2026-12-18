#!/usr/bin/env python3
"""
add_robots_layer.py  (PC 에서 로봇마다 한 번 실행)

~/multi/nav2_params_ns.yaml 를 읽어서 로봇 전용 설정 ~/multi/nav2_params_<ns>.yaml 을 만든다.
  1) local/global costmap 에 robots_layer(ObstacleLayer) 추가 → 입력 /<ns>/other_robots_scan
  2) costmap 의 모든 observation source topic 을 절대 경로 /<ns>/... 로 바꿈
     (상대 경로 'scan_filtered' 가 /<ns>/global_costmap/scan_filtered 처럼
      costmap 노드 아래로 풀려서 실제 라이다를 못 받는 문제 방지)
  3) transform_tolerance 를 TF_TOL 초로 늘림
     (Wi-Fi 지연·로봇/PC 시계 차이로 로봇 TF 가 0.6~2 s 늦게 와서
      controller 가 "Transform data too old ... Failed to transform end pose" 로 목표를 버리는 문제 방지)
  4) local costmap 에 static_layer(지도 벽) 추가
     (라이다는 로봇 몸체를 지우려고 가까운 거리를 잘라내서, 구석에서 회전할 때 바로 옆·뒤 벽이
      local costmap 에서 사라짐 → 회전하다 벽에 부딪힘. 지도 벽은 항상 남아 있게 함)
  5) global costmap inflation 을 넓고 완만하게 (12-07)
     (NavFn 은 최단 경로라 ㄱ자 모퉁이에서 안쪽 벽 모서리에 붙어 대각선으로 꺾음 → 벽에 붙어 주행 실패.
      벽 비용이 통로 가운데까지 천천히 줄어들게 하면 경로가 통로 가운데를 따라감)
  6) controller 를 RotationShimController 로 감쌈 (12-07)
     (집에서 아래를 보고 서 있다가 왼쪽 경로로 출발하면 전진하며 돌아서 안쪽 모서리로 파고듦.
      경로 방향과 45° 넘게 다르면 먼저 제자리 회전으로 방향을 맞춘 뒤 출발)
  7) Shim 안의 실제 주행 제어기를 DWB → Regulated Pure Pursuit 로 (12-07)
     (DWB 는 경로를 30~40 cm 벗어나 모퉁이를 질러감. RPP 는 경로를 따라감. 도착 방향은 Shim 이 맞춤)
     예전 DWB 로 되돌리기: python3 ~/multi/add_robots_layer.py robot1 --dwb
  9) 도착 허용 오차 xy_goal_tolerance 0.25 → 0.08 (12-14: 문 앞 회전 지점을 지나쳐 서서 회전하다 벽에 닿을 뻔함)
  8) footprint 를 실제 로봇 모양(바퀴축 기준 비대칭)으로 (12-14)
     (구동 바퀴가 앞쪽 → base_link(바퀴축)에서 앞 0.10 m, 뒤 0.50 m. 예전 footprint 는 바퀴축을 가운데로 둔
      ±0.35 m 사각형이라 뒤쪽이 실제보다 짧게 잡혀 회전할 때 벽에 부딪힘). 값은 fleet_manager.py 와 같게

실행:  python3 ~/multi/add_robots_layer.py robot1
       python3 ~/multi/add_robots_layer.py robot2
"""
import copy
import os
import re
import sys

import yaml

ROBOTS_LAYER = {
    'plugin': 'nav2_costmap_2d::ObstacleLayer',
    'enabled': True,
    'footprint_clearing_enabled': False,
    'observation_sources': 'robots',
    'robots': {
        'topic': 'other_robots_scan',          # 아래에서 /<ns>/other_robots_scan 으로 바뀜
        'data_type': 'LaserScan',
        'marking': True,
        'clearing': True,
        'inf_is_valid': True,
        'min_obstacle_height': -1.0,
        'max_obstacle_height': 2.0,
        'obstacle_max_range': 6.0,
        'obstacle_min_range': 0.0,
        'raytrace_max_range': 6.5,
        'raytrace_min_range': 0.0,
        'expected_update_rate': 0.0,
        'observation_persistence': 0.0,
    },
}


TF_TOL = 3.0
GOAL_XY_TOL = 0.08    # 도착 허용 오차 (기본 0.25 → 정해진 지점에서 회전하려면 작게)
# 로봇 모양 (fleet_manager.py 의 AXLE_TO_FRONT / AXLE_TO_REAR / HALF_WIDTH 와 같게) + 여유
AXLE_TO_FRONT, AXLE_TO_REAR, HALF_WIDTH, FP_MARGIN = 0.10, 0.50, 0.20, 0.05
FOOTPRINT = '[[{f:.2f}, {w:.2f}], [{f:.2f}, -{w:.2f}], [-{r:.2f}, -{w:.2f}], [-{r:.2f}, {w:.2f}]]'.format(
    f=AXLE_TO_FRONT + FP_MARGIN, r=AXLE_TO_REAR + FP_MARGIN, w=HALF_WIDTH + FP_MARGIN)
# global costmap inflation: 반경은 가장 넓은 통로 폭의 절반 이상, cost_scaling_factor 는 작을수록 완만(가운데 선호)
GLOBAL_INFLATION_RADIUS = 1.0
GLOBAL_COST_SCALING = 2.5


SHIM = 'nav2_rotation_shim_controller::RotationShimController'
SHIM_PARAMS = {
    'angular_dist_threshold': 0.785,      # 경로 방향과 45° 넘게 다르면 먼저 제자리 회전
    'forward_sampling_distance': 0.5,     # 로봇 앞 0.5 m 경로 점의 방향을 목표 방향으로
    'rotate_to_heading_angular_vel': 0.6,
    'max_angular_accel': 1.0,
    'simulate_ahead_time': 1.0,           # 회전 중 충돌 검사
    'rotate_to_goal_heading': False,
}


RPP = 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
# RPP: 앞쪽 lookahead 거리의 경로 점을 따라가는 방식 → 전역 경로(통로 가운데)를 충실히 따라감.
#      DWB 는 '목표 쪽으로 빨리' 점수 때문에 모퉁이를 질러 안쪽 벽으로 파고들었음 (12-07 영상)
RPP_PARAMS = {
    'desired_linear_vel': 0.22,
    'lookahead_dist': 0.5,
    'min_lookahead_dist': 0.3,
    'max_lookahead_dist': 0.8,
    'lookahead_time': 1.5,
    'use_velocity_scaled_lookahead_dist': False,
    'min_approach_linear_velocity': 0.05,
    'approach_velocity_scaling_dist': 0.6,
    'use_collision_detection': True,
    'max_allowed_time_to_collision_up_to_carrot': 1.0,
    'use_regulated_linear_velocity_scaling': True,        # 급커브에서 감속
    'regulated_linear_scaling_min_radius': 0.9,
    'regulated_linear_scaling_min_speed': 0.08,
    'use_cost_regulated_linear_velocity_scaling': True,   # 벽 가까우면 감속
    'cost_scaling_dist': 0.4,
    'cost_scaling_gain': 1.0,
    'use_rotate_to_heading': False,                       # 회전은 RotationShim 이 담당
    'allow_reversing': False,
    'max_robot_pose_search_dist': 10.0,
}
# 'python3 add_robots_layer.py robot1 --dwb' 로 실행하면 예전처럼 DWB 를 그대로 씀
USE_DWB = '--dwb' in sys.argv
# 12-15: costmap(경로·장애물)은 가상벽 지도 /<ns>/map_nav, AMCL 은 실제 벽 지도 /<ns>/map 을 쓰게 나눔
#   (가상벽만 있는 지도로 AMCL 을 하면 열린 공간(과수원 쪽)에서 위치·방향이 틀어짐)
#   예전처럼 지도 하나만 쓰기: python3 ~/multi/add_robots_layer.py robot1 --single-map
SINGLE_MAP = '--single-map' in sys.argv


def set_goal_tolerance(doc):
    p = find_node(doc, 'controller_server')
    if p is None:
        return
    ids = str(p.get('goal_checker_plugins', '')).replace('[', ' ').replace(']', ' ').replace(',', ' ').replace("'", ' ').replace('"', ' ').split()
    for gid in ids or ['general_goal_checker', 'goal_checker']:
        g = p.get(gid)
        if isinstance(g, dict):
            old = g.get('xy_goal_tolerance')
            g['xy_goal_tolerance'] = GOAL_XY_TOL
            print(f'controller_server.{gid}.xy_goal_tolerance: {old} → {GOAL_XY_TOL}')


def add_rotation_shim(doc):
    p = find_node(doc, 'controller_server')
    if p is None:
        print('(skip) controller_server 없음')
        return
    ids = str(p.get('controller_plugins', 'FollowPath')).replace('[', ' ').replace(']', ' ').replace(',', ' ').replace("'", ' ').replace('"', ' ').split()
    cid = ids[0] if ids else 'FollowPath'
    c = p.get(cid)
    if not isinstance(c, dict):
        print(f'(skip) controller_server.{cid} 없음')
        return
    if c.get('plugin') != SHIM:
        c['primary_controller'] = c.get('plugin', 'dwb_core::DWBLocalPlanner')
        c['plugin'] = SHIM
    for k, v in SHIM_PARAMS.items():
        c.setdefault(k, v)
    if USE_DWB:
        c['primary_controller'] = 'dwb_core::DWBLocalPlanner'
        c['rotate_to_goal_heading'] = False       # DWB 가 도착 방향 맞춤
    else:
        c['primary_controller'] = RPP
        c['rotate_to_goal_heading'] = True        # RPP 는 도착 방향을 안 맞추므로 Shim 이 마지막에 회전
        for k, v in RPP_PARAMS.items():
            c[k] = v
    print(f'controller_server.{cid}: RotationShim + primary {c["primary_controller"]}')


def find_node(doc, name):
    for key, val in doc.items():
        if key.rstrip('/').split('/')[-1] == name and isinstance(val, dict) and 'ros__parameters' in val:
            return val['ros__parameters']
    return None


def set_tolerances(doc):
    for name in ('controller_server', 'bt_navigator', 'behavior_server'):
        p = find_node(doc, name)
        if p is None:
            print(f'(skip) {name} 없음')
            continue
        p['transform_tolerance'] = TF_TOL
        print(f'{name}.transform_tolerance = {TF_TOL}')
        if name == 'controller_server':
            for cid in str(p.get('controller_plugins', 'FollowPath')).replace('[', ' ').replace(']', ' ').replace(',', ' ').replace("'", ' ').split():
                if isinstance(p.get(cid), dict):
                    p[cid]['transform_tolerance'] = TF_TOL
                    print(f'controller_server.{cid}.transform_tolerance = {TF_TOL}')


def add_static_to_local(params, ns):
    plugins = list(params.get('plugins', []))
    if 'static_layer' not in plugins:
        plugins.insert(0, 'static_layer')
    params['plugins'] = plugins
    params['static_layer'] = {
        'plugin': 'nav2_costmap_2d::StaticLayer',
        'enabled': True,
        'map_subscribe_transient_local': True,
        'map_topic': costmap_map_topic(ns),
    }
    print(f'local_costmap: static_layer 추가 (map_topic {costmap_map_topic(ns)}), plugins = {plugins}')


def costmap_map_topic(ns):
    return f'/{ns}/map' if SINGLE_MAP else f'/{ns}/map_nav'


def set_global_map_topic(params, ns):
    layer = params.get('static_layer')
    if not isinstance(layer, dict):
        print('(경고) global_costmap.static_layer 없음 → map_topic 못 바꿈')
        return
    layer['map_topic'] = costmap_map_topic(ns)
    layer['map_subscribe_transient_local'] = True
    print(f'global_costmap.static_layer.map_topic = {layer["map_topic"]}')


def set_global_inflation(params):
    layer = params.get('inflation_layer')
    if not isinstance(layer, dict):
        print('(skip) global_costmap.inflation_layer 없음')
        return
    old = (layer.get('inflation_radius'), layer.get('cost_scaling_factor'))
    layer['inflation_radius'] = GLOBAL_INFLATION_RADIUS
    layer['cost_scaling_factor'] = GLOBAL_COST_SCALING
    print(f'global_costmap.inflation_layer: radius {old[0]} → {GLOBAL_INFLATION_RADIUS}, '
          f'cost_scaling_factor {old[1]} → {GLOBAL_COST_SCALING}')


def find_costmap(doc, name):
    for key, val in doc.items():
        if key.endswith(name) and isinstance(val, dict) and name in val:
            return val[name]['ros__parameters']
    raise KeyError(f'{name} not found (keys: {list(doc)})')


def add_layer(params, label):
    plugins = list(params.get('plugins', []))
    if 'robots_layer' not in plugins:
        idx = plugins.index('inflation_layer') if 'inflation_layer' in plugins else len(plugins)
        plugins.insert(idx, 'robots_layer')   # inflation 보다 앞 → 상대 로봇 주변도 inflation 됨
    params['plugins'] = plugins
    params['robots_layer'] = copy.deepcopy(ROBOTS_LAYER)  # 같은 dict 재사용 시 YAML alias 생김
    print(f'{label}: plugins = {plugins}')


def absolutize_topics(params, ns, label):
    for pname in params.get('plugins', []):
        layer = params.get(pname)
        if not isinstance(layer, dict) or 'observation_sources' not in layer:
            continue
        for src in str(layer['observation_sources']).split():
            s = layer.get(src)
            if isinstance(s, dict) and 'topic' in s:
                t = str(s['topic']).lstrip('/')
                if t.startswith(ns + '/'):
                    t = t[len(ns) + 1:]
                s['topic'] = f'/{ns}/{t}'
                print(f'{label}.{pname}.{src}.topic = {s["topic"]}')


def main():
    if len(sys.argv) < 2:
        sys.exit('usage: add_robots_layer.py <robot_ns> [src.yaml] [dst.yaml]')
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    ns = args[0].strip('/')
    src = os.path.expanduser(args[1] if len(args) > 1 else '~/multi/nav2_params_ns.yaml')
    dst = os.path.expanduser(args[2] if len(args) > 2 else f'~/multi/nav2_params_{ns}.yaml')
    with open(src) as f:
        doc = yaml.safe_load(f)
    for name in ('local_costmap', 'global_costmap'):
        p = find_costmap(doc, name)
        add_layer(p, name)
        absolutize_topics(p, ns, name)
        p['transform_tolerance'] = TF_TOL
        print(f'{name}.transform_tolerance = {TF_TOL}')
        p['footprint'] = FOOTPRINT
        p.pop('robot_radius', None)
        print(f'{name}.footprint = {FOOTPRINT}')
    add_static_to_local(find_costmap(doc, 'local_costmap'), ns)
    set_global_inflation(find_costmap(doc, 'global_costmap'))
    set_global_map_topic(find_costmap(doc, 'global_costmap'), ns)
    set_tolerances(doc)
    add_rotation_shim(doc)
    set_goal_tolerance(doc)
    text = yaml.safe_dump(doc, sort_keys=False, default_flow_style=False, allow_unicode=True)
    if re.search(r'(^|\s)[&*]id\d+', text):
        sys.exit('ERROR: YAML alias(&id/*id) 가 생겼어요. ROS 가 읽을 수 없습니다.')
    with open(dst, 'w') as f:
        f.write(text)
    print(f'written: {dst}')


if __name__ == '__main__':
    main()

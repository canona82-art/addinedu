#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""지도(map.yaml/pgm)에서 '벽에서 일정 거리 떨어진 한 바퀴 경로'를 자동 생성한다.

원리
  1) 지도의 빈 공간(free)에서 각 칸이 가장 가까운 벽까지 몇 m 떨어졌는지 계산 (거리 변환)
  2) 거리 == offset 인 등고선을 따면, 모든 벽을 offset 만큼 띄워서 따라가는 폐곡선이 된다
     (벽 끝을 돌아 나오는 U턴도 자동으로 반원 형태가 됨)
  3) 시작점(로봇 대기 위치)에서 가장 가까운 점부터 시작하도록 회전,
     벽이 로봇 왼쪽에 오도록(시계 방향) 또는 오른쪽(반시계) 방향 정렬
  4) step 간격으로 다시 샘플링하고 각 점의 진행 방향(yaw)을 계산해 YAML로 저장

사용 예
  python3 make_wall_path.py 1f_map_f.yaml --offset 0.11 --start 1.2 0.13 --direction cw \
      --block 1.09 1.84 1.86 2.36
  → wall_path.yaml, wall_path_preview.png 생성
  --block x1 y1 x2 y2 : 들어가면 안 되는 구역(예: 엘리베이터)을 사각형으로 막는다. 여러 번 지정 가능.
      막힌 구역의 테두리를 벽처럼 취급하므로, 경로는 그 바깥을 offset 만큼 띄워서 지나간다.

필요 패키지: numpy, scipy, scikit-image, pillow, pyyaml
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage
from skimage import measure


def load_map(yaml_path: Path):
    meta = yaml.safe_load(yaml_path.read_text())
    img_path = Path(meta['image'])
    if not img_path.is_absolute():
        img_path = yaml_path.parent / img_path
    img = np.array(Image.open(img_path).convert('L')).astype(float)
    if meta.get('negate', 0):
        img = 255.0 - img
    occ_prob = (255.0 - img) / 255.0
    free = occ_prob < float(meta.get('free_thresh', 0.196))
    return meta, free


def offset_loop(free, res, offset):
    # 지도 바깥은 벽으로 취급
    padded = np.pad(free, 1, constant_values=False)
    dist, idx = ndimage.distance_transform_edt(padded, return_indices=True)
    contours = measure.find_contours(dist * res, offset)
    if not contours:
        raise SystemExit(f'offset {offset} m 등고선이 없습니다. offset을 줄여 보세요.')
    loop = max(contours, key=len)              # 가장 긴 폐곡선 = 벽 전체를 감싸는 경로
    return loop - 1.0, contours, idx - 1       # 패딩 보정


def widen_convex_turns(pts, idx, meta, height, offset, radius, wall_left, step):
    """벽 쪽으로 꺾이는(볼록 모서리/벽 끝을 도는) 구간만 반경을 offset → radius로 키운다.

    Pure Pursuit는 곡선 안쪽을 가로지르는데, 이런 구간에서는 안쪽이 곧 벽이다.
    반경 R 원을 lookahead L로 추종하면 실제 반경은 약 sqrt(R² - L²)가 되므로
    R = sqrt(offset² + L²)로 두면 실제로 offset 만큼 떨어져 돈다.
    """
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    n = len(pts)
    k = max(2, int(round(0.15 / step)))
    head = np.arctan2(np.roll(pts[:, 1], -1) - pts[:, 1], np.roll(pts[:, 0], -1) - pts[:, 0])
    turn = np.angle(np.exp(1j * (np.roll(head, -k) - np.roll(head, k))))
    if not wall_left:
        turn = -turn
    # 꺾임 정도(0.3~1.2 rad)에 비례해 0~1 가중치 → 직선부는 그대로, U턴 정점은 최대로
    weight = np.clip((turn - 0.3) / 0.9, 0.0, 1.0)
    out = pts.copy()
    for i in np.where(weight > 0)[0]:
        c = int((pts[i, 0] - ox) / res)
        r = int(height - (pts[i, 1] - oy) / res)
        r = min(max(r, 0), idx.shape[1] - 1)
        c = min(max(c, 0), idx.shape[2] - 1)
        wr, wc = idx[0][r, c], idx[1][r, c]
        wall = np.array([ox + (wc + 0.5) * res, oy + (height - wr - 0.5) * res])
        v = pts[i] - wall
        dlen = np.linalg.norm(v)
        if dlen > 1e-6:
            target = offset + (radius - offset) * weight[i]
            out[i] = wall + v / dlen * max(dlen, target)
    return out


def to_world(rc, meta, height):
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    x = ox + (rc[:, 1] + 0.5) * res
    y = oy + (height - rc[:, 0] - 0.5) * res
    return np.column_stack([x, y])


def resample(pts, step):
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(int(s[-1] / step), 2)
    t = np.linspace(0.0, s[-1], n + 1)
    return np.column_stack([np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])]), s[-1]


def smooth_closed(pts, window):
    if window <= 1:
        return pts
    k = np.ones(window) / window
    ext = np.vstack([pts[-window:], pts, pts[:window]])
    out = np.column_stack([np.convolve(ext[:, i], k, mode='same') for i in range(2)])
    return out[window:-window]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml', type=Path)
    ap.add_argument('--offset', type=float, default=0.11, help='벽 중심선에서 로봇 중심까지 거리 [m]')
    ap.add_argument('--step', type=float, default=0.05, help='웨이포인트 간격 [m]')
    ap.add_argument('--start', type=float, nargs=2, default=[1.2, 0.13], help='시작/복귀 위치 x y [m]')
    ap.add_argument('--start-yaw', type=float, default=1.5708, help='복귀 후 최종 yaw [rad]')
    ap.add_argument('--direction', choices=['cw', 'ccw'], default='cw',
                    help='cw: 벽이 로봇 왼쪽 (그림의 방향), ccw: 벽이 오른쪽')
    ap.add_argument('--smooth', type=int, default=3, help='이동평균 창 크기(점 개수), 1이면 끔')
    ap.add_argument('--lookahead', type=float, default=0.12,
                    help='컨트롤러 lookahead_dist [m]. 벽 끝/볼록 모서리를 도는 반경을 sqrt(offset²+lookahead²)로 키워 '
                         'Pure Pursuit의 안쪽 파고듦을 보정. 0이면 보정 안 함')
    ap.add_argument('--block', type=float, nargs=4, action='append', default=[],
                    metavar=('X1', 'Y1', 'X2', 'Y2'),
                    help='진입 금지 사각형 [m, map 좌표]. 예: 엘리베이터 --block 1.09 1.84 1.86 2.36')
    ap.add_argument('--out', type=Path, default=Path('wall_path.yaml'))
    args = ap.parse_args()

    meta, free = load_map(args.map_yaml)
    res = float(meta['resolution'])
    h = free.shape[0]
    ox0, oy0 = float(meta['origin'][0]), float(meta['origin'][1])
    for x1, y1, x2, y2 in args.block:
        c1, c2 = sorted((int(round((x1 - ox0) / res)), int(round((x2 - ox0) / res))))
        r1, r2 = sorted((int(round(h - (y1 - oy0) / res)), int(round(h - (y2 - oy0) / res))))
        free[max(r1, 0):max(r2, 0), max(c1, 0):max(c2, 0)] = False
        print(f'진입 금지 구역: x {x1}~{x2}, y {y1}~{y2}')
    loop_rc, all_rc, idx = offset_loop(free, res, args.offset)
    pts = to_world(loop_rc, meta, h)
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]

    # 방향 정렬 (shoelace 면적 > 0 이면 반시계)
    area = 0.5 * np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    if (args.direction == 'cw' and area > 0) or (args.direction == 'ccw' and area < 0):
        pts = pts[::-1]

    # 시작점에 가장 가까운 점부터 시작
    start = np.array(args.start)
    i0 = int(np.argmin(np.linalg.norm(pts - start, axis=1)))
    pts = np.roll(pts, -i0, axis=0)
    pts, _ = resample(np.vstack([pts, pts[:1]]), args.step)
    pts = pts[:-1]
    if args.lookahead > 0:
        radius = math.hypot(args.offset, args.lookahead)
        pts = widen_convex_turns(pts, idx, meta, h, args.offset, radius,
                                 args.direction == 'cw', args.step)
    pts = smooth_closed(pts, args.smooth)
    pts = np.vstack([pts, pts[:1]])           # 닫기
    pts, length = resample(pts, args.step)

    # 시작 위치 → 루프 → 시작 위치
    pts = np.vstack([start, pts[1:-1], start])
    yaw = np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0]))
    yaw = np.append(yaw, args.start_yaw)

    poses = [{'x': round(float(x), 4), 'y': round(float(y), 4), 'yaw': round(float(t), 4)}
             for (x, y), t in zip(pts, yaw)]
    args.out.write_text(yaml.safe_dump({
        'frame_id': 'map', 'offset': args.offset, 'step': args.step,
        'blocked': [list(b) for b in args.block],
        'length_m': round(float(length), 3), 'poses': poses,
    }, allow_unicode=True, sort_keys=False))

    # 미리보기 이미지
    base = np.where(free, 255, 0).astype(np.uint8)
    rgb = np.stack([base] * 3, -1)
    scale = 3
    img = Image.fromarray(rgb).resize((rgb.shape[1] * scale, rgb.shape[0] * scale), Image.NEAREST)
    from PIL import ImageDraw
    d = ImageDraw.Draw(img)
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])

    def px(p):
        return ((p[0] - ox) / res * scale, (h - (p[1] - oy) / res) * scale)

    xy = [px(p) for p in pts]
    d.line(xy, fill=(60, 120, 230), width=2)
    for k in range(0, len(pts) - 1, 12):           # 진행 방향 화살표
        a, b = np.array(xy[k]), np.array(xy[k + 1])
        v = b - a
        if np.linalg.norm(v) < 1e-6:
            continue
        v = v / np.linalg.norm(v) * 9
        nrm = np.array([-v[1], v[0]]) * 0.6
        d.polygon([tuple(a + v), tuple(a - nrm), tuple(a + nrm)], fill=(230, 80, 40))
    sx, sy = px(start)
    d.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(30, 160, 80))
    preview = args.out.with_name(args.out.stem + '_preview.png')
    img.save(preview)
    print(f'loop length {length:.2f} m, {len(poses)} poses -> {args.out}, {preview}')
    if len(all_rc) > 1:
        print(f'참고: 등고선 {len(all_rc)}개 중 가장 긴 것을 사용 (나머지는 섬/좁은 틈)')


if __name__ == '__main__':
    main()

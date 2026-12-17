#!/usr/bin/env python3
"""
Global Path Planning & Path Smoothing for Track 4 (Dijkstra + Periodic B-Spline).
Loads F1Tenth_map.yaml / .pgm, finds the inner track island, computes the
minimum-cost closed-loop centerline using Dijkstra weighted by inverse squared
wall clearance, and smooths it with a periodic B-spline (zero loop-closure kink).
Outputs:
  - waypoints_raw.csv
  - waypoints_smooth.csv (x, y, yaw, curvature, target_speed)
"""
import argparse
import csv
import heapq
import os
import yaml
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import binary_closing, distance_transform_edt, label
from scipy.interpolate import splprep, splev


def load_map(yaml_path: str):
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    img = np.array(Image.open(img_path).convert('L'))
    img = np.flipud(img)
    resolution = float(meta['resolution'])
    origin = meta['origin']
    return img, resolution, origin


def find_inner_island_centroid(free_mask: np.ndarray):
    obs = ~free_mask
    labeled, num = label(obs)
    border_labels = set(labeled[0, :]) | set(labeled[-1, :]) | set(labeled[:, 0]) | set(labeled[:, -1])
    best_lbl = None
    best_area = 0
    for lbl in range(1, num + 1):
        if lbl in border_labels:
            continue
        area = int(np.sum(labeled == lbl))
        if area > best_area:
            best_area = area
            best_lbl = lbl
    if best_lbl is None:
        ys, xs = np.where(free_mask)
        return float(np.mean(ys)), float(np.mean(xs))
    ys, xs = np.where(labeled == best_lbl)
    return float(np.mean(ys)), float(np.mean(xs))


def extract_dijkstra_centerline(img: np.ndarray, resolution: float, origin: list):
    free_mask = img > 250
    free_mask = binary_closing(free_mask, iterations=2)
    dist = distance_transform_edt(free_mask)

    cy, cx = find_inner_island_centroid(free_mask)
    cy_i, cx_i = int(round(cy)), int(round(cx))

    found = False
    came_from = {}
    start = goal = None

    for clearance_m in (0.45, 0.35, 0.25, 0.15):
        safe = dist >= (clearance_m / resolution)
        h, w = safe.shape
        ray_xs = np.where(safe[cy_i, cx_i:])[0]
        if len(ray_xs) == 0:
            continue
        best_rx = cx_i + ray_xs[int(np.argmax(dist[cy_i, cx_i + ray_xs]))]
        start = (cy_i - 1, best_rx)
        goal = (cy_i + 1, best_rx)
        if not safe[start] or not safe[goal]:
            continue

        blocked = ~safe.copy()
        blocked[cy_i, cx_i:] = True
        blocked[start] = False
        blocked[goal] = False

        # Squared inverse clearance keeps the path dead-center away from both walls
        cost_map = 1.0 / (dist ** 2 + 1e-3)
        pq = [(0.0, start)]
        g_score = {start: 0.0}
        came_from = {}
        neighbors = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                     (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]

        while pq:
            cur_cost, (y, x) = heapq.heappop(pq)
            if (y, x) == goal:
                found = True
                break
            if cur_cost > g_score.get((y, x), float('inf')):
                continue
            for dy, dx, step_len in neighbors:
                ny, nx = y + dy, x + dx
                if 0 <= ny < h and 0 <= nx < w and not blocked[ny, nx]:
                    new_cost = cur_cost + step_len * cost_map[ny, nx]
                    if new_cost < g_score.get((ny, nx), float('inf')):
                        g_score[(ny, nx)] = new_cost
                        came_from[(ny, nx)] = (y, x)
                        heapq.heappush(pq, (new_cost, (ny, nx)))
        if found:
            break

    if not found:
        raise RuntimeError('Dijkstra could not find a closed loop around the island.')

    path = []
    cur = goal
    while cur != start:
        path.append(cur)
        cur = came_from[cur]
    path.append(start)
    path.reverse()

    pts = np.array(path, dtype=np.float64)
    world_x = origin[0] + pts[:, 1] * resolution
    world_y = origin[1] + pts[:, 0] * resolution
    return np.column_stack((world_x, world_y)), dist


def smooth_waypoints(
    raw_pts: np.ndarray,
    num_points: int = 800,
    base_speed: float = 1.1,
    min_speed: float = 0.80,
    curvature_gain: float = 3.0,
):
    step = max(1, len(raw_pts) // 100)
    sub = raw_pts[::step]
    tck, _ = splprep([sub[:, 0], sub[:, 1]], s=0.5, per=True)
    u_new = np.linspace(0.0, 1.0, num_points, endpoint=False)
    x_s, y_s = splev(u_new, tck)
    dx, dy = splev(u_new, tck, der=1)
    ddx, ddy = splev(u_new, tck, der=2)

    yaws = np.arctan2(dy, dx)
    denom = np.power(dx**2 + dy**2, 1.5) + 1e-9
    curvature = np.abs(dx * ddy - dy * ddx) / denom

    speeds = base_speed / (1.0 + curvature_gain * curvature)
    speeds = np.clip(speeds, min_speed, base_speed)
    return np.column_stack((x_s, y_s, yaws, curvature, speeds))


def save_csv(path: str, data: np.ndarray, header: list):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', default='/home/nabin/autodrive_ws/track4_solution/maps/F1Tenth_map.yaml')
    parser.add_argument('--out_dir', default='/home/nabin/autodrive_ws/track4_solution/maps')
    parser.add_argument('--base_speed', type=float, default=1.1)
    parser.add_argument('--min_speed', type=float, default=0.80)
    parser.add_argument('--start_x', type=float, default=None)
    parser.add_argument('--start_y', type=float, default=None)
    args = parser.parse_args()

    img, res, origin = load_map(args.map)
    raw_pts, dist_px = extract_dijkstra_centerline(img, res, origin)
    smooth_pts = smooth_waypoints(raw_pts, base_speed=args.base_speed, min_speed=args.min_speed)

    # Optionally rotate index 0 to closest point to spawn and align forward (+X) heading
    if args.start_x is not None and args.start_y is not None:
        dists = np.linalg.norm(smooth_pts[:, :2] - np.array([args.start_x, args.start_y]), axis=1)
        idx0 = int(np.argmin(dists))
        smooth_pts = np.roll(smooth_pts, -idx0, axis=0)
        # Ensure waypoint[0] -> waypoint[5] heads in +X (matching Track 4 spawn yaw=0)
        if smooth_pts[5, 0] < smooth_pts[0, 0]:
            smooth_pts = smooth_pts[::-1].copy()
            smooth_pts = np.roll(smooth_pts, 1, axis=0)
            smooth_pts[:, 2] = (smooth_pts[:, 2] + np.pi + np.pi) % (2 * np.pi) - np.pi
        print(f'Rotated & aligned waypoint[0] to spawn ({args.start_x:.2f}, {args.start_y:.2f}), dist={dists[idx0]:.3f}m')

    # Check minimum wall clearance of smoothed path
    clearances = []
    h, w = dist_px.shape
    for x, y in smooth_pts[:, :2]:
        px = int(round((x - origin[0]) / res))
        py = int(round((y - origin[1]) / res))
        c = dist_px[py, px] * res if (0 <= py < h and 0 <= px < w) else 0.0
        clearances.append(c)
    print(f'Smoothed path wall clearance: min={min(clearances):.3f}m, mean={np.mean(clearances):.3f}m, max_curv={smooth_pts[:,3].max():.3f}')

    raw_csv = os.path.join(args.out_dir, 'waypoints_raw.csv')
    smooth_csv = os.path.join(args.out_dir, 'waypoints_smooth.csv')
    save_csv(raw_csv, raw_pts, ['x', 'y'])
    save_csv(smooth_csv, smooth_pts, ['x', 'y', 'yaw', 'curvature', 'target_speed'])

    # Save preview image
    with open(args.map, 'r') as f:
        meta = yaml.safe_load(f)
    vis = Image.open(os.path.join(os.path.dirname(args.map), meta['image'])).convert('RGB')
    vw, vh = vis.size
    draw = ImageDraw.Draw(vis)
    pts_px = [((x - origin[0]) / res, vh - 1 - (y - origin[1]) / res) for x, y in smooth_pts[:, :2]]
    for i in range(len(pts_px)):
        draw.line([pts_px[i], pts_px[(i + 1) % len(pts_px)]], fill=(0, 200, 0), width=1)
    vis.resize((vw * 3, vh * 3), Image.NEAREST).save(os.path.join(args.out_dir, 'F1Tenth_map_preview.png'))
    print(f'Saved {len(raw_pts)} raw & {len(smooth_pts)} smoothed waypoints + F1Tenth_map_preview.png')


if __name__ == '__main__':
    main()

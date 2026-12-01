"""
Measure how far a SLAM map is from the true apartment, room by room.

    python3 eval/compare_map.py <slam_map.yaml> <true_map.yaml>

The true map comes from Unity (SimLab > Export True Map): the scene's colliders at the lidar's height,
1 cm cells. For every occupied cell of the SLAM map, the script finds the nearest truly occupied point and
fits the rigid shift and rotation that best lines them up (a few rounds of ICP), for the whole map and for
each room. A perfect map gives 0 cm and 0 degrees everywhere; a map built with drifting odometry shows a
different shift in each room.
Only numpy is needed.
"""
import math
import os
import sys

import numpy as np
import yaml

ROOMS = {   # map frame, m (x0, x1, y0, y1)
    'hallway': (-1.5, 1.4, -1.5, 1.5),
    'bedroom': (1.4, 4.5, -1.5, 1.5),
    'kitchen': (-1.5, 1.4, 1.5, 6.5),
    'living room': (1.4, 4.5, 1.5, 6.5),
}


def load(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    raw = open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb').read().split(maxsplit=4)
    w, h = int(raw[1]), int(raw[2])
    img = np.frombuffer(raw[4], np.uint8)[:w * h].reshape(h, w)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    rows, cols = np.nonzero(img < 50)                       # occupied
    # A cell's position is its lower-left corner (origin + index * resolution). Measured: with cell
    # centres instead, every room of a slam_toolbox map came out shifted by the same ~half a cell
    # (-1.7, -1.6 cm at 5 cm); with corners the shift is within 1 cm in every room.
    x = ox + cols * res
    y = oy + (h - 1 - rows) * res                           # image row 0 is the top
    return np.column_stack([x, y]), (img < 50), res, (ox, oy), h


def nearest_index_grid(occ, max_steps):
    """For every cell, the (row, col) of a nearby occupied cell, grown outward max_steps cells (BFS)."""
    h, w = occ.shape
    near = np.full((h, w, 2), -1, dtype=np.int32)
    rr, cc = np.nonzero(occ)
    near[rr, cc, 0], near[rr, cc, 1] = rr, cc
    for _ in range(max_steps):
        unset = near[:, :, 0] < 0
        if not unset.any():
            break
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            src = np.roll(near, (dr, dc), axis=(0, 1))
            take = unset & (src[:, :, 0] >= 0)
            near[take] = src[take]
            unset &= ~take
    return near


def fit_rigid(a, b):
    """Least-squares rotation + translation taking points a onto points b."""
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = (u @ vt).T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = (u @ vt).T
    return r, cb - r @ ca


def icp(points, truth_xy, rounds=15, max_pair=0.15):
    r_total, t_total = np.eye(2), np.zeros(2)
    p = points.copy()
    for _ in range(rounds):
        q = truth_xy(p)
        d = np.linalg.norm(q - p, axis=1)
        keep = d < max_pair
        if keep.sum() < 20:
            break
        r, t = fit_rigid(p[keep], q[keep])
        p = p @ r.T + t
        r_total, t_total = r @ r_total, r @ t_total + t
    q = truth_xy(p)
    resid = np.linalg.norm(q - p, axis=1)
    return r_total, t_total, resid


def main():
    slam_pts, _, slam_res, _, _ = load(sys.argv[1])
    _, true_occ, tres, (tox, toy), th = load(sys.argv[2])
    near = nearest_index_grid(true_occ, int(0.2 / tres))

    def truth_xy(p):
        cols = np.clip(((p[:, 0] - tox) / tres).astype(int), 0, true_occ.shape[1] - 1)
        rows = np.clip(th - 1 - ((p[:, 1] - toy) / tres).astype(int), 0, true_occ.shape[0] - 1)
        n = near[rows, cols]
        out = p.copy()
        ok = n[:, 0] >= 0
        out[ok, 0] = tox + (n[ok, 1] + 0.5) * tres
        out[ok, 1] = toy + (th - 1 - n[ok, 0] + 0.5) * tres
        out[~ok] = p[~ok] + 1.0                               # nothing near: treated as far away
        return out

    print(f'SLAM map: {len(slam_pts)} occupied cells at {slam_res * 100:.0f} cm; truth at {tres * 100:.0f} cm')
    print(f'{"region":12s} {"cells":>6s}  {"shift x":>8s} {"shift y":>8s} {"rotation":>9s}  '
          f'{"residual median / 90%":>22s}')
    for name, box in [('whole map', None)] + list(ROOMS.items()):
        if box:
            x0, x1, y0, y1 = box
            sel = ((slam_pts[:, 0] >= x0) & (slam_pts[:, 0] < x1)
                   & (slam_pts[:, 1] >= y0) & (slam_pts[:, 1] < y1))
            pts = slam_pts[sel]
        else:
            pts = slam_pts
        r, t, resid = icp(pts, truth_xy)
        rot = math.degrees(math.atan2(r[1, 0], r[0, 0]))
        # Shift of the region's middle, which is what a robot standing there would feel.
        c = pts.mean(0)
        shift = (r @ c + t) - c
        print(f'{name:12s} {len(pts):6d}  {shift[0] * 100:+7.1f}cm {shift[1] * 100:+7.1f}cm '
              f'{rot:+8.2f}°  {np.median(resid) * 100:9.1f} / {np.percentile(resid, 90) * 100:4.1f} cm')
    print('Shift = how far the SLAM map must move to sit on the true walls there.')


if __name__ == '__main__':
    main()

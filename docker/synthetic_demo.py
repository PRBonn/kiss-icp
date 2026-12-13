"""KISS-ICP on a synthetic LiDAR sequence (no download needed).

A static world (ground plane, two building facades and random boxes) is sampled as a
point cloud. A virtual sensor drives along a curved path; for every pose a random
subset of the world points within range is expressed in the sensor frame, with 1 cm
noise. KISS-ICP (default parameters, no deskewing) estimates the trajectory, which is
compared with the ground truth using the package's own ATE metric.
Prints "[demo] RESULT: PASS|FAIL".
"""

import os
import sys

import numpy as np

from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
from kiss_icp.metrics import absolute_trajectory_error

N_FRAMES = int(os.environ.get("KISS_ICP_SYNTH_FRAMES", "100"))
MAX_ATE = float(os.environ.get("KISS_ICP_SYNTH_MAX_ATE", "0.2"))
RANGE = 40.0


def box_surface(rng, center, size, n):
    """Points on the 4 vertical faces and the top of an axis-aligned box."""
    cx, cy, sx, sy, sz = center[0], center[1], size[0], size[1], size[2]
    pts = rng.uniform([-0.5, -0.5, 0.0], [0.5, 0.5, 1.0], size=(n, 3)) * [sx, sy, sz]
    face = rng.integers(0, 5, n)
    pts[face == 0, 0] = -sx / 2
    pts[face == 1, 0] = sx / 2
    pts[face == 2, 1] = -sy / 2
    pts[face == 3, 1] = sy / 2
    pts[face == 4, 2] = sz
    return pts + [cx, cy, 0.0]


def make_world(rng):
    parts = [
        # ground
        np.c_[rng.uniform(-60, 160, (400000, 2)), np.zeros(400000)],
    ]
    # two facades along a curved street, with windows (gaps) for structure
    for side in (-1, 1):
        x = rng.uniform(-60, 160, 300000)
        z = rng.uniform(0, 12, 300000)
        keep = ~((np.mod(x, 6.0) < 2.0) & (np.mod(z, 4.0) > 1.5) & (np.mod(z, 4.0) < 3.0))
        x, z = x[keep], z[keep]
        y = side * 15.0 + 0.002 * x**2 - 0.05 * x
        parts.append(np.c_[x, y, z])
    # random boxes (cars, poles, bins)
    for _ in range(150):
        c = rng.uniform([-55, -12], [155, 12])
        c[1] += 0.002 * c[0] ** 2 - 0.05 * c[0]
        size = rng.uniform([0.3, 0.3, 0.8], [4.5, 2.0, 3.0])
        parts.append(box_surface(rng, c, size, 3000))
    return np.vstack(parts)


def make_trajectory():
    poses = []
    for i in range(N_FRAMES):
        x = 1.0 * i
        y = 0.002 * x**2 - 0.05 * x
        yaw = np.arctan(0.004 * x - 0.05) + 0.05 * np.sin(0.1 * i)
        T = np.eye(4)
        c, s = np.cos(yaw), np.sin(yaw)
        T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        T[:3, 3] = [x, y, 1.73]
        poses.append(T)
    poses = np.array(poses)
    return np.linalg.inv(poses[0]) @ poses, poses[0]


def main():
    rng = np.random.default_rng(0)
    world = make_world(rng)
    gt, T0 = make_trajectory()

    config = load_config(None)
    config.data.deskew = False
    config.data.max_range = RANGE
    config.mapping.voxel_size = RANGE / 100.0
    odom = KissICP(config)

    est = np.zeros_like(gt)
    for i, T_rel in enumerate(gt):
        T = T0 @ T_rel
        d = np.linalg.norm(world[:, :2] - T[:2, 3], axis=1)
        local = world[d < RANGE]
        local = local[rng.choice(len(local), size=min(len(local), 60000), replace=False)]
        scan = (local - T[:3, 3]) @ T[:3, :3]
        scan += rng.normal(0.0, 0.01, scan.shape)
        odom.register_frame(scan, np.zeros(len(scan)))
        est[i] = odom.last_pose

    are, ate = absolute_trajectory_error(gt, est)
    drift = np.linalg.norm(gt[-1, :3, 3] - est[-1, :3, 3])
    length = np.sum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))
    print(f"[demo] synthetic sequence: {N_FRAMES} scans, {length:.1f} m path")
    print(f"[demo] ATE = {ate:.4f} m, ARE = {are:.5f} rad, final drift = {drift:.4f} m")
    ok = ate < MAX_ATE
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

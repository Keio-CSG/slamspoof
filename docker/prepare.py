#!/usr/bin/env python3
"""Stage 1: unmodified bag -> KISS-ICP trajectory, frame-wise SMVS, 16 placements (4 per SMVS bin of Table I)."""
import csv
import os
import time
from multiprocessing import Pool

import numpy as np

import common

BINS = [(-10000, -6000), (-6000, -3000), (-3000, -1000), (-1000, np.inf)]


# The released node scores the whole cloud. These two drop far and low (ground) points before scoring.
MAX_RANGE = float(os.environ.get("SMVS_MAX_RANGE", "inf"))
MIN_Z = float(os.environ.get("SMVS_MIN_Z", "-inf"))


def job(args):
    idx, cloud = args
    np.random.seed(idx)
    cloud = cloud[(np.hypot(cloud[:, 0], cloud[:, 1]) < MAX_RANGE) & (cloud[:, 2] > MIN_Z)]
    return common.frame_smvs(cloud)


def main():
    out = os.environ["OUT"]
    times, clouds = common.read_clouds(os.environ.get("BAG", "/data/10_11.bag"))
    start = time.time()
    poses = common.run_kiss(clouds)
    print(f"KISS-ICP on {len(clouds)} scans: {time.time() - start:.1f} s, path "
          f"{np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1).sum():.1f} m, "
          f"end {np.round(poses[-1, :3, 3], 2)}")
    start = time.time()
    with Pool(3) as pool:
        res = np.array(pool.map(job, list(enumerate(clouds)), chunksize=8))
    smvs, direction = res[:, 0], res[:, 1]
    print(f"SMVS: {time.time() - start:.1f} s, min {smvs.min():.0f} median {np.median(smvs):.0f} max {smvs.max():.0f}")
    np.savez(os.path.join(out, "stage1.npz"), times=times, poses=poses, smvs=smvs, direction=direction)
    print("frames below -10000:", int((smvs <= -10000).sum()))
    yaw = common.yaw_of(poses)
    with open(os.path.join(out, "placements.csv"), "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["id", "bin", "frame", "smvs", "x", "y"])
        num = 0
        for b, (low, high) in enumerate(BINS):
            idx = np.where((smvs > low) & (smvs <= high))[0]
            print(f"bin {low}..{high}: {len(idx)} frames", idx[:3], idx[-3:])
            if len(idx) == 0:
                continue
            for k in np.unique(np.linspace(0, len(idx) - 1, 6)[1:-1].astype(int)):
                i = idx[k]
                ang = np.radians(direction[i] + yaw[i])
                x, y = poses[i, 0, 3] + 12 * np.cos(ang), poses[i, 1, 3] + 12 * np.sin(ang)
                writer.writerow([num, b, i, round(smvs[i], 1), round(x, 3), round(y, 3)])
                num += 1
    print(open(os.path.join(out, "placements.csv")).read())


if __name__ == "__main__":
    main()

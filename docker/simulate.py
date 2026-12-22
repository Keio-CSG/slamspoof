#!/usr/bin/env python3
"""Stage 2: for every placement and mode, edit the recorded clouds offline with the released functions, run the
SLAM algorithm on them and write the APE against its own trajectory on the unmodified bag.

ALGO=kiss: KISS-ICP in 3 worker processes. ALGO=aloam: A-LOAM nodes (docker/aloam_headless.launch), fed in lockstep:
the next scan is published only when the mapping node has answered, so no scan is dropped.
Needs a running roscore (the released functions read ROS parameters).
"""
import csv
import os
import subprocess
import time
from multiprocessing import Pool, current_process

import numpy as np
import rospy

import common

OUT = os.environ["OUT"]
ALGO = os.environ.get("ALGO", "kiss")
REPEATS = int(os.environ.get("REPEATS", "1"))
MODES = os.environ.get("MODES", "removal,static").split(",")
TAG = os.environ.get("TAG", ALGO)
FIX_ANGLES = os.environ.get("FIX_ANGLES", "0") == "1"
ONLY = os.environ.get("PLACEMENTS", "")
TIMES, CLOUDS = common.read_clouds(os.environ.get("BAG", "/data/10_11.bag"))
STAGE1 = dict(np.load(os.path.join(OUT, "stage1.npz")))


class Aloam:
    """Feeds clouds to a fresh set of A-LOAM nodes and collects /aft_mapped_to_init."""

    def __init__(self):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2

        self.poses = {}
        self.pub = rospy.Publisher("/velodyne_points", PointCloud2, queue_size=5)
        rospy.Subscriber("/aft_mapped_to_init", Odometry, self.callback, queue_size=100)

    def callback(self, msg):
        from scipy.spatial.transform import Rotation

        pose, quat = np.eye(4), msg.pose.pose.orientation
        pos = msg.pose.pose.position
        pose[:3, :3] = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w]).as_matrix()
        pose[:3, 3] = pos.x, pos.y, pos.z
        self.poses[round(msg.header.stamp.to_sec() * 10)] = pose

    def run(self, clouds):
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header

        self.poses = {}
        launch = os.path.join(os.path.dirname(os.path.abspath(__file__)), "aloam_headless.launch")
        nodes = subprocess.Popen(["roslaunch", launch], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        while self.pub.get_num_connections() < 1:
            time.sleep(0.1)
        time.sleep(2)
        missed = 0
        for i, cloud in enumerate(clouds):
            head = Header(stamp=rospy.Time.from_sec(1000 + 0.1 * i), frame_id="velodyne")
            msg = point_cloud2.create_cloud_xyz32(head, [])
            msg.width, msg.data = len(cloud), cloud.astype(np.float32).tobytes()
            msg.row_step = len(msg.data)
            self.pub.publish(msg)
            limit = time.time() + 3
            while 10000 + i not in self.poses and time.time() < limit:
                time.sleep(0.001)
            missed += 10000 + i not in self.poses
        nodes.terminate()
        nodes.wait()
        while self.pub.get_num_connections() > 0:
            time.sleep(0.1)
        if missed:
            print("scans without an answer:", missed)
        last, poses = np.eye(4), []
        for i in range(len(clouds)):
            last = self.poses.get(10000 + i, last)
            poses.append(last)
        return np.array(poses)


def edited(place, mode, seed):
    np.random.seed(seed)
    xy = STAGE1["poses"][:, :2, 3]
    yaws = common.yaw_of(STAGE1["poses"]) if FIX_ANGLES else [None] * len(CLOUDS)
    source = float(place["x"]), float(place["y"])
    pairs = [common.edit_cloud(c, p, source, mode, y) for c, p, y in zip(CLOUDS, xy, yaws)]
    return [p[0] for p in pairs], sum(p[1] for p in pairs)


def row(place, mode, rep, poses, ref, count):
    trans, rot = common.ape(poses, ref)
    return [ALGO, mode, place["id"], place["bin"], place["smvs"], rep, count, round(trans, 4), round(rot, 3)]


def pin():
    """One core per worker: KISS-ICP's TBB pool otherwise starts a thread per host core and fights the CPU quota."""
    cores = sorted(os.sched_getaffinity(0))
    os.sched_setaffinity(0, {cores[-1 - (current_process()._identity[0] - 1) % len(cores)]})


def kiss_job(task):
    place, mode, rep = task
    clouds, count = edited(place, mode, rep)
    return row(place, mode, rep, common.run_kiss(clouds), STAGE1["poses"], count)


def main():
    with open(os.path.join(OUT, "placements.csv")) as handle:
        places = [p for p in csv.DictReader(handle) if not ONLY or p["id"] in ONLY.split(",")]
    tasks = [(p, m, r) for r in range(REPEATS) for p in places for m in MODES]
    with open(os.path.join(OUT, f"runs_{TAG}.csv"), "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow("algo mode placement bin smvs repeat edited_scans ape_m ape_deg".split())

        def save(line):
            writer.writerow(line)
            handle.flush()
            print(*line, flush=True)

        if ALGO == "kiss":
            with Pool(3, initializer=pin) as pool:
                for line in pool.imap(kiss_job, tasks):
                    save(line)
            return
        rospy.init_node("aloam_feeder", disable_signals=True)
        slam = Aloam()
        start = time.time()
        ref = slam.run(CLOUDS)
        np.save(os.path.join(OUT, f"benign_{TAG}.npy"), ref)
        print(f"A-LOAM on the unmodified bag: {time.time() - start:.0f} s, end {np.round(ref[-1, :3, 3], 2)}, "
              f"APE against KISS-ICP {common.ape(ref, STAGE1['poses'])}", flush=True)
        for place, mode, rep in tasks:
            clouds, count = edited(place, mode, rep)
            save(row(place, mode, rep, slam.run(clouds), ref, count))


if __name__ == "__main__":
    main()

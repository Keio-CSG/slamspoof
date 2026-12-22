"""Shared pieces of the offline evaluation: bag reading, SLAM runners, SMVS, the released point-cloud simulation."""
import sys
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))

import functions.bag2array as bag2array  # noqa: E402
import functions.calc_smvs as calc_smvs  # noqa: E402
import functions.spoofing_sim as spoofing_sim  # noqa: E402
import registration_separated  # noqa: E402
import spoofing_editer_imu as editor  # noqa: E402

# config.json of the repository
RANGE_DEG, RADIUS, WALL = 80, 30.0, 15.0
MIN_DIST, MAX_DIST, MIN_HEIGHT = 0.0, 30.0, -2.0


def read_clouds(bag, topic="/velodyne_points"):
    """Return (bag times relative to the first scan, list of Nx3 float32 clouds)."""
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    times, clouds = [], []
    with Reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        for conn, stamp, raw in reader.messages(connections=conns):
            msg = store.deserialize_ros1(raw, conn.msgtype)
            data = np.asarray(msg.data).reshape(-1, msg.point_step)[:, :12]
            clouds.append(np.ascontiguousarray(data).view(np.float32).copy())
            times.append(stamp / 1e9)
    times = np.array(times)
    return times - times[0], clouds


def run_kiss(clouds):
    """KISS-ICP with the parameters of the authors' earlier launch/run_slam.launch (commit 5192dba)."""
    from kiss_icp.config import load_config
    from kiss_icp.kiss_icp import KissICP

    cfg = load_config(None, deskew=False, max_range=100.0)
    cfg.data.min_range = 0.0
    cfg.mapping.voxel_size = 1.0  # max_range / 100, the default when voxel_size is empty
    odo = KissICP(config=cfg)
    for cloud in clouds:
        odo.register_frame(cloud.astype(np.float64), np.zeros(len(cloud)))
    return np.array(odo.poses)


def frame_smvs(cloud):
    """Frame-wise SMVS and 72 sector scores, as SpoofingSimulation.py computes them with the launch parameters."""
    points, score = registration_separated.execute_gicp(cloud, 1, 0.25, 0.1)
    _, theta = calc_smvs.cartesian2polar(points[:, 0], points[:, 1])
    angles, scores = calc_smvs.count_eigen_score(theta, score, 5)
    scores = np.array(scores)
    # cartesian2polar adds 180 deg: take it off again to get the sensor-frame azimuth of the best sector
    return calc_smvs.global_score_polar(scores, "HFR"), angles[int(np.argmax(scores))] - 180.0


def yaw_of(poses):
    return np.degrees(np.arctan2(poses[:, 1, 0], poses[:, 0, 0]))


def turn(points, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.column_stack((c * points[:, 0] - s * points[:, 1], s * points[:, 0] + c * points[:, 1], points[:, 2]))


def edit_cloud(cloud, xy, source_xy, mode, yaw=None):
    """One iteration of the loop of spoofing_editer_imu.py::main, with the released functions.

    The released code takes the direction to the source in the map frame, applies it in the sensor frame, and
    selects no points when the lower limit of the sector is below 0 deg. With yaw given, the cloud is turned so
    that the source lies at 90 deg in the sensor frame, edited by the same functions, and turned back.
    """
    if not editor.check_spoofing_condition(xy[0], xy[1], source_xy[0], source_xy[1], RADIUS):
        return cloud, False
    pts = bag2array.distance_filter(cloud[:, 0], cloud[:, 1], cloud[:, 2], MIN_DIST, MAX_DIST)
    pts = np.vstack(bag2array.height_filter(*pts, MIN_HEIGHT)).T
    angle = editor.decide_spoofing_param(xy[0], xy[1], source_xy[0], source_xy[1])
    if yaw is not None:
        offset = 90.0 - (angle - yaw)
        pts, angle = turn(pts, offset), 90.0
    if mode == "removal":
        out = spoofing_sim.spoof_main(pts, angle, RANGE_DEG)
    else:
        out = spoofing_sim.injection_main(pts, angle, RANGE_DEG, WALL)
    out = np.vstack(out).T
    if yaw is not None:
        out = turn(out, -offset)
    return out.astype(np.float32), True


def ape(est, ref):
    """RMSE of translation [m] and of rotation [deg], without alignment."""
    n = min(len(est), len(ref))
    est, ref = est[:n], ref[:n]
    trans = np.linalg.norm(est[:, :3, 3] - ref[:, :3, 3], axis=1)
    rel = np.einsum("nji,njk->nik", ref[:, :3, :3], est[:, :3, :3])
    cos = np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)
    rot = np.degrees(np.arccos(cos))
    return float(np.sqrt(np.mean(trans**2))), float(np.sqrt(np.mean(rot**2)))

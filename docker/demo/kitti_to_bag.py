#!/usr/bin/env python3
"""Convert a KITTI odometry sequence plus its KITTI Raw IMU data to a bag like the sample released with FAR-LIO.

Topics, frames and time stamps follow test-data-kitti-seq04: /kitti/velo/pointcloud (velo_link, x y z i),
/kitti/oxts/imu (imu_link), /tf_static (base_link -> imu_link -> velo_link) and /ground_truth (poses of the LiDAR
relative to its first pose, although child_frame_id says camera_left).

The scans of the released sample differ from the KITTI scans by what looks like motion distortion, in proportion to the
azimuth of each point (found by comparing both). --redistort does the same, to within 3 cm;
without it the scans stay as published.

Inputs:
  --scans  folder with 000000.bin ... (KITTI odometry velodyne, or velodyne_points/data of KITTI Raw)
  --drive  folder <date>_drive_<n>_sync of KITTI Raw with oxts/ and velodyne_points/timestamps.txt
  --calib  folder of the date with calib_imu_to_velo.txt and calib_velo_to_cam.txt
  --poses  ground truth of the odometry benchmark, e.g. poses/07.txt
"""
import argparse
import array
import datetime
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

BASE_TO_IMU = (-1.405, 0.32, 0.93)  # base_link -> imu_link of the released sample


def read_stamps(path):
    """Time stamps in ns (UTC)."""
    out = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        head, frac = line.strip().split(".")
        moment = datetime.datetime.strptime(head, "%Y-%m-%d %H:%M:%S").replace(tzinfo=datetime.timezone.utc)
        out.append(int(moment.timestamp()) * 10**9 + int(frac.ljust(9, "0")))
    return out


def read_rigid(path):
    rows = dict(line.split(":", 1) for line in Path(path).read_text().splitlines() if ":" in line)
    mat = np.eye(4)
    mat[:3, :3] = np.array(rows["R"].split(), float).reshape(3, 3)
    mat[:3, 3] = np.array(rows["T"].split(), float)
    return mat


def set_stamp(header, stamp, frame):
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
    header.frame_id = frame


def redistort(points, prev_pose, pose, scale):
    """Undo KITTI's motion compensation like the released sample: move each point back along the last pose change."""
    step = np.linalg.inv(prev_pose) @ pose
    frac = -scale * np.arctan2(points[:, 1], points[:, 0])[:, None] / (2 * np.pi)
    turn = frac * Rotation.from_matrix(step[:3, :3]).as_rotvec()
    shift = frac * step[:3, 3]
    return (Rotation.from_rotvec(turn).apply(points) + shift).astype(np.float32)


def static_tf(stamp, parent, child, mat):
    msg = TransformStamped()
    set_stamp(msg.header, stamp, parent)
    msg.child_frame_id = child
    t, r = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = map(float, mat[:3, 3])
    r.x, r.y, r.z, r.w = map(float, Rotation.from_matrix(mat[:3, :3]).as_quat())
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("scans", "drive", "calib", "poses", "out"):
        parser.add_argument(f"--{name}", required=True, type=Path)
    parser.add_argument("--start", type=int, default=0, help="first frame of the sequence in the raw drive")
    parser.add_argument("--redistort", action="store_true", help="put motion distortion back, as in the released sample")
    args = parser.parse_args()

    poses = np.loadtxt(args.poses).reshape(-1, 3, 4)
    lidar_stamps = read_stamps(args.drive / "velodyne_points" / "timestamps.txt")
    imu_stamps = read_stamps(args.drive / "oxts" / "timestamps.txt")
    velo_from_imu = read_rigid(args.calib / "calib_imu_to_velo.txt")
    velo_from_cam = np.linalg.inv(read_rigid(args.calib / "calib_velo_to_cam.txt"))
    base_from_imu = np.eye(4)
    base_from_imu[:3, 3] = BASE_TO_IMU

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.out), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    topics = {
        "/ground_truth": "nav_msgs/msg/Odometry",
        "/kitti/velo/pointcloud": "sensor_msgs/msg/PointCloud2",
        "/kitti/oxts/imu": "sensor_msgs/msg/Imu",
        "/tf_static": "tf2_msgs/msg/TFMessage",
    }
    for idx, (name, kind) in enumerate(topics.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=idx, name=name, type=kind, serialization_format="cdr"))

    cam_from_velo = np.linalg.inv(velo_from_cam)
    track = [velo_from_cam @ np.vstack([pose, [0, 0, 0, 1]]) @ cam_from_velo for pose in poses]
    for k, lidar in enumerate(track):
        stamp = lidar_stamps[args.start + k]
        truth = Odometry()
        set_stamp(truth.header, stamp, "local_cartesian")
        truth.child_frame_id = "camera_left"
        p, q = truth.pose.pose.position, truth.pose.pose.orientation
        p.x, p.y, p.z = map(float, lidar[:3, 3])
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(lidar[:3, :3]).as_quat())
        writer.write("/ground_truth", serialize_message(truth), stamp)

        scan = np.fromfile(args.scans / f"{k:06d}.bin", np.float32).reshape(-1, 4)
        if args.redistort:
            j = max(k, 1)
            i = args.start + j
            scale = (imu_stamps[i] - imu_stamps[i - 1]) / (lidar_stamps[i] - lidar_stamps[i - 1])
            scan[:, :3] = redistort(scan[:, :3], track[j - 1], track[j], scale)
        cloud = PointCloud2(height=1, width=len(scan), point_step=16, row_step=16 * len(scan))
        set_stamp(cloud.header, stamp, "velo_link")
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate("xyzi")]
        cloud.data = array.array("B", scan.tobytes())
        writer.write("/kitti/velo/pointcloud", serialize_message(cloud), stamp)

        stamp = imu_stamps[args.start + k]
        tfs = TFMessage(transforms=[static_tf(stamp, "base_link", "imu_link", base_from_imu),
                                    static_tf(stamp, "imu_link", "velo_link", np.linalg.inv(velo_from_imu))])
        writer.write("/tf_static", serialize_message(tfs), stamp)
        vals = np.loadtxt(args.drive / "oxts" / "data" / f"{args.start + k:010d}.txt")
        imu = Imu()
        set_stamp(imu.header, stamp, "imu_link")
        o, w, a = imu.orientation, imu.angular_velocity, imu.linear_acceleration
        o.x, o.y, o.z, o.w = map(float, Rotation.from_euler("xyz", vals[3:6]).as_quat())
        a.x, a.y, a.z = map(float, vals[14:17])
        w.x, w.y, w.z = map(float, vals[20:23])
        writer.write("/kitti/oxts/imu", serialize_message(imu), stamp)
    writer.close()
    length = float(np.sum(np.linalg.norm(np.diff(poses[:, :, 3], axis=0), axis=1)))
    print(f"{args.out}: {len(poses)} scans, {length:.0f} m, {math.ceil((lidar_stamps[args.start + len(poses) - 1] - lidar_stamps[args.start]) / 1e9)} s")


if __name__ == "__main__":
    main()

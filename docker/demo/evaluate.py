#!/usr/bin/env python3
"""Score recorded FAR-LIO runs against the ground truth of the bag with evo (Table II of the paper)."""
import argparse
import copy
import csv
from pathlib import Path

import numpy as np
import rosbag2_py
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# FAR-LIO column of Table II: APE [m], RPE [% per 100 m]
PAPER = {"00": (9.79, 1.31), "01": (108.25, 1.09), "02": (32.9, 1.35), "04": (3.60, 1.21), "05": (3.45, 0.94),
         "06": (3.57, 0.89), "07": (1.37, 0.80), "08": (16.36, 1.51), "09": (8.05, 0.89), "10": (4.38, 1.36)}
APE_FACTOR, RPE_FACTOR = 1.3, 1.25  # margin of the pass criterion
VELO_TO_BASE = (0.594, -0.013, -1.733)  # base_link origin in velo_link axes, from /tf_static (rotation below 1 deg)
OUTPUTS = {"fused": "/core/state/odometry", "lidar": "/core/state/lidar_odometry"}
DEBUG = "/debug/core/state/LidarOdometry"


def read(bag, wanted):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    kinds = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [w for w in wanted if w in kinds]
    out = {w: [] for w in wanted}
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    while reader.has_next():
        name, raw, _ = reader.read_next()
        out[name].append(deserialize_message(raw, get_message(kinds[name])))
    return out


def trajectory(msgs):
    rows = {}
    for m in msgs:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        rows[m.header.stamp.sec + m.header.stamp.nanosec * 1e-9] = (p.x, p.y, p.z, q.w, q.x, q.y, q.z)
    stamps = np.array(sorted(rows))
    vals = np.array([rows[s] for s in stamps])
    return PoseTrajectory3D(vals[:, :3], vals[:, 3:], stamps)


def ape(truth, est):
    metric = metrics.APE(metrics.PoseRelation.translation_part)
    metric.process_data((truth, est))
    return metric.get_statistic(metrics.StatisticsType.rmse)


def rpe(truth, est, all_pairs=True):
    metric = metrics.RPE(metrics.PoseRelation.translation_part, 100, metrics.Unit.meters, all_pairs=all_pairs)
    metric.process_data((truth, est))
    return metric.get_statistic(metrics.StatisticsType.rmse)


def at_base_link(truth):
    """The ground truth describes the LiDAR, the estimate base_link: move it there, start at the origin."""
    lever = np.array(VELO_TO_BASE)
    poses = np.array(truth.poses_se3)
    moved = poses[:, :3, 3] + poses[:, :3, :3] @ lever
    return PoseTrajectory3D(moved - moved[0], truth.orientations_quat_wxyz, truth.timestamps)


def score(truth, est):
    ref, est = sync.associate_trajectories(truth, est, max_diff=0.02)
    aligned = copy.deepcopy(est)
    aligned.align(ref)
    return {"poses": est.num_poses, "ape": ape(ref, est), "ape_base_link": ape(at_base_link(ref), est), "rpe": rpe(ref, est),
            "rpe_consecutive": rpe(ref, est, all_pairs=False), "ape_aligned": ape(ref, aligned),
            "end_error": float(np.linalg.norm(ref.positions_xyz[-1] - est.positions_xyz[-1]))}


def debug_signals(data, names):
    """Values of the tsl debug signals, matched by the hash of their definition."""
    defs = {d.definition_hash: d for d in data.get(DEBUG + "/def", [])}
    out = {n: [] for n in names}
    for msg in data.get(DEBUG, []):
        definition = defs.get(msg.definition_hash)
        if definition is None:
            continue
        for field in definition.get_fields_and_field_types():
            if not field.endswith("_names"):
                continue
            keys = getattr(definition, field)
            for name in names:
                if name in keys:
                    out[name].append(getattr(msg, field[:-6] + "_values")[keys.index(name)])
    return {n: np.array(v, float) for n, v in out.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--seq", required=True)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()

    source = read(args.bag, ["/ground_truth"])
    truth = trajectory(source["/ground_truth"])
    print(f"[demo] KITTI {args.seq}: {truth.num_poses} ground-truth poses, {truth.path_length:.0f} m")
    best, rows = None, []
    for run in args.runs:
        data = read(run / "bag", [*OUTPUTS.values(), DEBUG, DEBUG + "/def"])
        for label, topic in OUTPUTS.items():
            msgs = data.get(topic, [])
            est = trajectory(msgs) if len(msgs) > 1 else None
            if est is None or est.path_length < 100:
                print(f"[demo] {run.name} {label}: {len(msgs)} msgs, too short to score")
                continue
            res = score(truth, est)
            np.savetxt(run / f"{label}.tum", np.column_stack(
                [est.timestamps, est.positions_xyz, np.roll(est.orientations_quat_wxyz, -1, axis=1)]), fmt="%.9f")
            print(f"[demo] {run.name} {label:5s}: {len(msgs)} msgs, {res['poses']} matched, APE {res['ape']:.2f} m, "
                  f"RPE {res['rpe']:.2f} % ({res['rpe_consecutive']:.2f} % on consecutive 100 m pieces), APE after Umeyama alignment {res['ape_aligned']:.2f} m, "
                  f"APE with the ground truth moved to base_link {res['ape_base_link']:.2f} m, end error {res['end_error']:.2f} m")
            rows.append({"seq": args.seq, "run": run.name, "output": label, "messages": len(msgs), **res})
            if label == "fused" and res["poses"] >= 0.95 * truth.num_poses and (best is None or res["ape"] < best["ape"]):
                best = res
        signals = debug_signals(data, ["node/cloud_callback_time", "registration/registration_time",
                                       "map/update_time", "registration/num_iter"])
        text = ", ".join(f"{n} mean {v.mean():.2f} median {np.median(v):.2f} max {v.max():.2f}"
                         for n, v in signals.items() if len(v))
        print(f"[demo] {run.name} per scan (times in ms): {text}")

    if rows:
        with open(args.runs[0].parent / f"seq{args.seq}_scores.csv", "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    paper_ape, paper_rpe = PAPER[args.seq]
    ok = best is not None and best["ape"] <= APE_FACTOR * paper_ape and best["rpe"] <= RPE_FACTOR * paper_rpe
    if best:
        print(f"[demo] best run: APE {best['ape']:.2f} m (paper {paper_ape}), RPE {best['rpe']:.2f} % (paper {paper_rpe})")
    print(f"[demo] criterion: APE <= {APE_FACTOR} x paper and RPE <= {RPE_FACTOR} x paper, at least 95 % of the poses")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

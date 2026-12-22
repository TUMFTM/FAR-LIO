---
venue: IROS
year: 2026
repo: TUMFTM__FAR-LIO
url: https://github.com/TUMFTM/FAR-LIO
commit: ef20510
paper: "FAR-LIO: Enabling High-Speed Autonomy through Fast, Accurate, and Robust LiDAR-Inertial Odometry"
languages: C++, CUDA
ros: ROS 2 Jazzy
upstream_docker: "Dockerfile works (built unmodified with the documented build argument CUDA_ARCHITECTURES=86 for the RTX 3090; the published ghcr.io image has kernels for 89 and 120 only)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/evaluate.py, docker/demo/kitti_to_bag.py, docker/demo/fastdds_shm.xml
base_image: nvidia/cuda:12.8.1-runtime-ubuntu24.04 (upstream image), demo layer on top
gpu_required: "yes"
data: "authors' KITTI 04 bag (412 MB, GitHub release); KITTI 00, 05 and 07 scans and ground truth from KITTI's public S3 zips plus the IMU files of KITTI Raw by range requests (no login)"
demo: "both FAR-LIO nodes (CUDA GICP odometry and 3D EKF) with the released configuration on a KITTI bag at real-time rate; APE and RPE with evo against Table II"
run_command: "docker build -f docker/Dockerfile --build-arg CUDA_ARCHITECTURES=86 -t far-lio:upstream . && docker build -f docker/Dockerfile.demo --build-arg BASE_IMAGE=far-lio:upstream -t osrr/tumftm__far-lio:demo docker/demo && docker run --rm --shm-size=512m --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -v <data>:/data:ro osrr/tumftm__far-lio:demo"
result: partial
result_detail: "KITTI, released configuration, best of 3 runs at 1.0x, fused output: APE 4.24 / 1.34 / 3.16 / 8.20 m on 04 / 07 / 05 / 00 against 3.60 / 1.37 / 3.45 / 9.79 m in Table II (criterion met); RPE 1.62 / 2.53 / 1.60 / 3.12 % per 100 m against 1.21 / 0.80 / 0.94 / 1.31 (criterion missed on all four; 1.3 to 3.2 times the paper); APE varies between runs (05 3.16-5.74 m, 00 8.20-15.73 m); callback 12-14 ms on an RTX 3090 with 3 CPUs against 9.59 ms on an RTX A5000 with 4; racing data private, MulRan behind a form, other methods and ablation not run"
fixes: "no upstream file changed; image built for the RTX 3090 with the documented CUDA_ARCHITECTURES=86; Fast DDS over shared memory instead of CycloneDDS, which lost the 2 MB clouds on our host; added a headless demo, an evaluation with evo and a KITTI-to-bag converter that follows the authors' bag"
image_size: 5.0 GB
build_minutes: 116 (nearly all of it downloads on a slow line; the colcon build took 12)
work_minutes: 240 (about 95 of them waiting for downloads)
date: "2026-12-22"
---

## Summary

FAR-LIO registers LiDAR scans with a sparsity-aware GICP on the GPU and fuses the poses with IMU data in a 100 Hz EKF.
The upstream Dockerfile builds unmodified, and the two nodes run with the released configuration. They were run at
real-time rate on four of the eleven KITTI sequences of Table II, three times each, as in the paper.

The best of three runs has an APE close to the paper on all four sequences (0.84 to 1.18 times the published value). The RPE is
1.3 to 3.2 times the published value and misses the criterion set beforehand on all four, so the result is partial. The paper
does not say how its RPE was computed, so this may be a difference of metric, but no definition we tried explains it.

The racing data (yas, mon) is not public and MulRan needs a request form, so those rows were not tried. The other methods
of Table II and the ablation (racing data only) were not run either.

## Repository

- `ros_packages/tam_odometry`: node `LidarOdometry` (executable `tam_cuda_gicp_ext`); the pipeline is in
  `lib_cpp/odometry_cpp` (undistortion, voxel downsampling, GICP, voxel hash map; CPU and CUDA versions).
- `ros_packages/tam_state_estimation_node`: node `StateEstimation` (`tam_state_estimation_node_ekf_3d_nh`); the EKF is in
  `lib_cpp/state_estimation_cpp`.
- `config/far-lio.yml`: the only configuration, already set for the KITTI sample. `docker-compose.yml` and `run.sh` start
  both nodes and a bag player on the host network.
- `docs/usage.md` links the sample bag (release `test-data-kitti-seq04`). There is no evaluation script.
- Checked: three closed issues and pull requests, none about accuracy or data. The only commit after ef20510 (fcdd5e7)
  changes citations.

## Steps

1. **Target and criterion, written before the first run.** Table II, FAR-LIO column (read from the page image and from the
   text), KITTI 04, 05, 07 and 00. evo, translation part, RMSE; APE without alignment, because 3.60 m on the 394 m of
   sequence 04 is not plausible for an aligned trajectory; RPE over 100 m, all pairs. Released configuration, 1.0x, three
   runs, best run compared (paper: "repeated three times, and the best performance is reported"). PASS per sequence:
   APE <= 1.3 x paper and RPE of the same run <= 1.25 x paper. The criterion was not changed afterwards.
2. **Upstream image.** `docker/Dockerfile` with `--build-arg CUDA_ARCHITECTURES=86` built at the first attempt
   (classic builder). The published image was not pulled: `docs/installation.md`
   says it holds kernels for 89 and 120, which an RTX 3090 (86) cannot run.
3. **Bags for the other sequences.** `kitti_to_bag.py` follows the released sample. For 04 its output equals the authors'
   bag in the ground truth, the static transforms and the IMU data (differences below 1e-7), and in the time stamps
   (about 1 microsecond).
4. **The scans of the released sample are not KITTI's.** Points differ by up to 0.86 m. The difference is a motion
   distortion: each point is moved back along the last pose change in proportion to its azimuth. A model of this
   (`--redistort`) reproduces the bag to 2.3 cm. The cloud has no time field, so the node gives every point the time 0 and
   its undistortion step changes nothing. The paper says the KITTI experiment uses "undistorted scans". Decided before the
   first run: 04 is judged on the released bag; 05, 07 and 00 use KITTI's scans as published. 04 was also run with those.
5. **Clouds lost over UDP.** With CycloneDDS (the upstream middleware) on the loopback interface, only 8 of the 271 scans
   gave a pose ("No pointcloud received for 24883ms!"; fused APE 189 m, almost without LiDAR). Clouds are 2 MB, the topic is best effort, and our host has the
   default `net.core.rmem_max` of 208 kB. Larger packets did not help. The demo uses Fast DDS over shared memory, which
   needs no change to the host. Upstream's own setup (host network, `docker0`) was not tried.
6. **A mistake of ours, corrected.** The first shared-memory profile set `maxMessageSize` to 16 MB. Some clouds then
   arrived damaged ("sequence size exceeds remaining buffer"): 11 of 2761 on 05. The option was removed and all sequences
   were repeated; no cloud was damaged after that. The earlier runs are not used below. Their APE / RPE were: 05 11.94 / 2.51,
   3.30 / 1.68 and 11.19 / 2.41; 07 1.30 / 2.49, 1.60 / 2.57 and 1.64 / 2.72; 04 with the released bag 4.25-4.30 / 1.62-1.64
   (four runs); 04 with KITTI's scans 4.14-4.17 / 1.62-1.63 (three runs). Single runs on 07 with the distortion put back
   (1.69 / 2.46) and at half speed (1.45 / 2.57) show that neither explains the RPE.
7. **GPU.** Power, temperature, clocks and Xid errors were logged during every run. No Xid error appeared. Alone, the demo
   drew at most 133 W at 50 C.

## Result

Fused odometry (`/core/state/odometry`), released configuration, 1.0x, 3 CPUs, RTX 3090:

| KITTI sequence | APE of the three runs, m | RPE of the three runs, % | Best run (APE / RPE) | Paper, Table II (APE / RPE) | Ratio (APE / RPE) | LiDAR poses of that run, RPE % | Criterion |
|---|---|---|---|---|---|---|---|
| 04 (released bag) | 4.24 / 4.28 / 4.30 | 1.62 / 1.64 / 1.62 | 4.24 / 1.62 | 3.60 / 1.21 | 1.18 / 1.34 | 1.30 | APE met, RPE missed |
| 07 (KITTI scans) | 1.34 / 1.73 / 1.66 | 2.53 / 2.54 / 2.71 | 1.34 / 2.53 | 1.37 / 0.80 | 0.98 / 3.16 | 1.20 | APE met, RPE missed |
| 05 (KITTI scans) | 5.74 / 3.71 / 3.16 | 2.27 / 1.70 / 1.60 | 3.16 / 1.60 | 3.45 / 0.94 | 0.92 / 1.70 | 1.20 | APE met, RPE missed |
| 00 (KITTI scans) | 15.73 / 15.68 / 8.20 | 3.27 / 3.08 / 3.12 | 8.20 / 3.12 | 9.79 / 1.31 | 0.84 / 2.38 | 1.82 | APE met, RPE missed |

- **APE.** The best runs are within 1.3 times the paper; 07, 05 and 00 are below it. Single runs vary a lot: two of
  three on 00 and one of three on 05 are about 1.6 times the paper. Nearly all of the error is vertical (04: 4.1 of
  4.2 m), which may come from a small tilt between the first LiDAR pose, where the ground truth starts, and gravity. After a Umeyama alignment 0.4-0.5 m are left on 04.
- **RPE.** The fused output is above the paper on every sequence. The registered LiDAR poses
  (`/core/state/lidar_odometry`), before the EKF, are closer. The roll and pitch of the fused output deviate more from the
  ground truth than those of the LiDAR poses on 07 (1.2 and 0.8 degrees against 0.9 and 0.6), and over 100 m this counts.
  The paper does not define its RPE further. Consecutive pairs, the mean instead of the RMSE, point distances and the KITTI
  devkit metric were tried afterwards; none gives 1.21 on 04 and 0.80 on 07 together. Which definition and which output
  were used is a question for the authors.
- **Start of the bag.** Sometimes the first scan is missed, because the node waits for the static transform, which
  comes 5 ms after the first cloud. The odometry then starts at zero one scan late (1.3 m on 04), which shifts the APE.
- **Default command** (one run, user `demo` of the image, released bag): APE 4.23 m, RPE 1.63 %.
- **KITTI's own scans on 04** give the same picture: APE 4.11-4.17 m, RPE 1.58-1.63 %.
- **Run time**, as an indication only: 12.3-14.1 ms per scan for the whole callback (means of the twelve runs); the paper
  reports 9.59 ms on an RTX A5000 and four cores at 3 GHz. Registration takes 2.1-2.5 ms and the map update 2.0-2.4 ms. In one run on 00 a
  single registration took 499 iterations and 106 ms.

Output of the demo on the released bag (three runs, shortened):

```
[demo] bag /data/test-data-kitti-seq04/kitti_20110930_seq_04, rate 1.0, 3 run(s), odometry tam_cuda_gicp_ext, results in /out
[demo] KITTI 04: 271 ground-truth poses, 394 m
[demo] seq04_run1 fused: 2798 msgs, 270 matched, APE 4.24 m, RPE 1.62 % (1.93 % on consecutive 100 m pieces)
[demo] seq04_run1 lidar: 271 msgs, 271 matched, APE 4.24 m, RPE 1.30 % (1.39 % on consecutive 100 m pieces)
[demo] seq04_run2 fused: 2798 msgs, 269 matched, APE 4.28 m, RPE 1.64 % (1.77 % on consecutive 100 m pieces)
[demo] seq04_run2 lidar: 271 msgs, 271 matched, APE 4.28 m, RPE 1.30 % (1.35 % on consecutive 100 m pieces)
[demo] seq04_run3 fused: 2788 msgs, 268 matched, APE 4.30 m, RPE 1.62 % (1.57 % on consecutive 100 m pieces)
[demo] seq04_run3 lidar: 270 msgs, 270 matched, APE 4.30 m, RPE 1.30 % (1.36 % on consecutive 100 m pieces)
[demo] best run: APE 4.24 m (paper 3.6), RPE 1.62 % (paper 1.21)
[demo] criterion: APE <= 1.3 x paper and RPE <= 1.25 x paper, at least 95 % of the poses
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TUMFTM__FAR-LIO.git
cd TUMFTM__FAR-LIO
git submodule update --init --recursive
# 86 = RTX 30xx, 89 = RTX 40xx, 120 = RTX 50xx
docker build -f docker/Dockerfile --build-arg CUDA_ARCHITECTURES=86 -t far-lio:upstream .
docker build -f docker/Dockerfile.demo --build-arg BASE_IMAGE=far-lio:upstream -t osrr/tumftm__far-lio:demo docker/demo

mkdir -p <data>
curl -fL -o <data>/seq04.zip https://github.com/TUMFTM/FAR-LIO/releases/download/test-data-kitti-seq04/test-data-kitti-seq04.zip
unzip <data>/seq04.zip -d <data>
docker run --rm --shm-size=512m --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e RUNS=3 -v <data>:/data:ro osrr/tumftm__far-lio:demo
```

Other sequences (07 = `2011_09_30_drive_0027`, 05 = `2011_09_30_drive_0018`, 00 = `2011_10_03_drive_0027`), with the
KITTI Raw drive (`oxts/` and `velodyne_points/`), the calibration of the day and the odometry poses in `<kitti>`:

```bash
docker run --rm --user $(id -u):$(id -g) -v <kitti>:/kitti:ro -v <data>:/out \
  osrr/tumftm__far-lio:demo python3 /opt/demo/kitti_to_bag.py --scans <folder with 000000.bin ...> \
  --drive /kitti/2011_09_30/2011_09_30_drive_0027_sync --calib /kitti/2011_09_30 --poses /kitti/poses/07.txt --out /out/plain_seq_07
# then the run command above with -e SEQ=07
```

The demo prints `[demo] RESULT: FAIL` for the criterion above, because of the RPE.

## Limitations / notes

- 4 of 18 rows of Table II; one method of five; no ablation (Table III) and no delay study (Fig. 5).
- Fast DDS over shared memory instead of CycloneDDS over UDP; 3 CPUs instead of 4; RTX 3090 instead of RTX A5000.
- The released configuration has `debug_mode: true`, which publishes the local map; `docs/analysis.md` calls this expensive.
  With `false`, one run on 04 took 13.8 ms per scan instead of 14.0 ms (APE 4.29 m, RPE 1.63 %).
- The runs are not repeatable to the centimetre: 05 varied between 3.16 and 5.74 m, 00 between 8.20 and 15.73 m.
  Reporting the best of three, as the paper does, hides this.
- The unit tests of the repository and the CPU nodes were not run. A CPU-only build exists (`BUILD_CUDA=OFF`).
- The machine was shared with other jobs, so the run times are only an indication.

## Reviewer note (2026-12-22)

- Result `partial` confirmed. All APE and RPE values of the twelve runs were recomputed from the recorded trajectories and KITTI's ground truth with a separate script (no evo): they agree within 0.02. The criterion was written before the first run.
- The estimate describes `base_link` and the ground truth the LiDAR, which adds an error in turns. Moving the ground truth to `base_link` lowers the RPE only a little: fused output of the best runs 1.62 / 2.44 / 1.49 / 3.01 % and LiDAR poses 1.30 / 1.06 / 1.07 / 1.67 % on 04 / 07 / 05 / 00, against 1.21 / 0.80 / 0.94 / 1.31 % in the paper. So it does not explain the gap of the fused output, and the verdict does not change. The LiDAR poses are then 1.07 to 1.33 times the paper.

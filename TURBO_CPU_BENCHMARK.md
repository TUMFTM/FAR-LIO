# FAR-LIO CPU frontend benchmark

## Changelog

- Add opt-in `BUILD_TURBO` with arena-backed voxel bricks, parallel insertion, and a shared worker pool.
- Fuse exact local nearest-neighbor search and GICP/ICP linearization; reuse correspondences when a geometric bound certifies the same nearest neighbor. Use AVX2/FMA with a scalar fallback and ordered reductions.
- Support Gauss–Newton and Levenberg–Marquardt. Use single-pass submap covariance by default; retain double-pass mode for comparison with the stock CPU path.
- Add standalone recorded replay and tests for nearest neighbors, covariances, poses, thread-count determinism, and steady-state allocations.

## Workload and hardware

20 consecutive recorded EDGAR frames; frame 0 initializes the submap and is excluded from frame latency. The replay times frame-map construction, GICP solve, and submap update, including the adaptive-density query. The 200 ms solve cap was lifted for the timing comparisons. Latency uses serialized TSC; scheduling was unrestricted.

Intel Core i7-1370P laptop: 6 P-cores / 12 threads and 8 E-cores / 8 threads, up to 5.2 GHz, 24 MiB L3, measured TSC 2.189 GHz. Linux 6.8, GCC 11.4, Release with `x86-64-v3` and LTO. Measurements cover the CPU frontend; the paper reports full LiDAR callbacks on its Xeon D / RTX A5000 target.

Downsampling follows the voxel-dependent spacing, so the 1 m downsampled workload has more input points than the 4 m workload. Counts below are from the eight-worker Turbo replay. Input and source counts are means per frame; submap count is after the last frame.

| Input | Voxel | Input points | GICP source points | Final submap points | Mean GN iterations |
|---|---:|---:|---:|---:|---:|
| Downsampled | 4 m | 25,623 | 14,574 | 24,242 | 15.89 |
| Full | 4 m | 128,584 | 17,391 | 31,300 | 15.63 |
| Downsampled | 1 m | 80,664 | 61,343 | 217,381 | 26.05 |
| Full | 1 m | 128,584 | 66,196 | 230,923 | 26.00 |

## Frame latency

Gauss–Newton GICP, milliseconds per frame. Stage columns show medians. This matrix compares the stock CPU baseline (double-pass map update) with Turbo CPU (default single-pass map update). Speedups use the same worker count, with the 20-worker rows compared against the eight-worker baseline.

| Input | Voxel | Implementation | Workers | Frame map | GICP solve | Map update | Total p50 | Total p95 | p50 speedup |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| Downsampled | 4 m | Stock CPU | 1 | 45.2 | 238.4 | 2.14 | 285.0 | 365.1 | — |
| | | Turbo CPU | 1 | 8.16 | 8.85 | 0.62 | 17.81 | 19.60 | 16.0× |
| | | Stock CPU | 4 | 13.8 | 75.2 | 1.38 | 90.3 | 114.0 | — |
| | | Turbo CPU | 4 | 2.46 | 2.84 | 0.35 | 5.64 | 6.99 | 16.0× |
| | | Stock CPU | 8 | 9.48 | 49.2 | 1.43 | 60.2 | 74.4 | — |
| | | Turbo CPU | 8 | 1.64 | 1.98 | 0.33 | 4.01 | 4.46 | 15.0× |
| | | Turbo CPU | 20 | 1.06 | 1.46 | 0.37 | 2.92 | 3.26 | 20.6× |
| Full | 4 m | Stock CPU | 1 | 63.0 | 347.5 | 5.31 | 415.7 | 476.4 | — |
| | | Turbo CPU | 1 | 12.13 | 11.39 | 2.38 | 25.82 | 28.09 | 16.1× |
| | | Stock CPU | 4 | 21.6 | 106.1 | 3.95 | 131.5 | 159.6 | — |
| | | Turbo CPU | 4 | 3.53 | 3.43 | 0.89 | 7.83 | 8.19 | 16.8× |
| | | Stock CPU | 8 | 16.2 | 68.4 | 3.89 | 88.6 | 106.6 | — |
| | | Turbo CPU | 8 | 2.41 | 2.22 | 0.88 | 5.56 | 6.22 | 15.9× |
| | | Turbo CPU | 20 | 1.80 | 1.69 | 0.88 | 4.35 | 5.09 | 20.4× |
| Downsampled | 1 m | Stock CPU | 1 | 158.3 | 1,599.9 | 26.8 | 1,785.6 | 2,314.9 | — |
| | | Turbo CPU | 1 | 32.92 | 94.38 | 5.69 | 133.58 | 157.45 | 13.4× |
| | | Stock CPU | 4 | 49.4 | 526.9 | 11.8 | 588.1 | 745.6 | — |
| | | Turbo CPU | 4 | 9.78 | 27.45 | 2.09 | 39.29 | 43.88 | 15.0× |
| | | Stock CPU | 8 | 35.6 | 345.5 | 9.91 | 391.5 | 494.1 | — |
| | | Turbo CPU | 8 | 6.36 | 17.63 | 1.71 | 25.78 | 29.15 | 15.2× |
| | | Turbo CPU | 20 | 4.10 | 11.71 | 1.32 | 17.09 | 20.60 | 22.9× |
| Full | 1 m | Stock CPU | 1 | 158.5 | 1,907.4 | 27.8 | 2,095.4 | 2,434.2 | — |
| | | Turbo CPU | 1 | 37.89 | 104.87 | 6.80 | 148.89 | 173.22 | 14.1× |
| | | Stock CPU | 4 | 51.5 | 587.1 | 12.3 | 648.4 | 754.6 | — |
| | | Turbo CPU | 4 | 11.03 | 30.56 | 2.68 | 44.10 | 50.22 | 14.7× |
| | | Stock CPU | 8 | 37.3 | 395.3 | 10.3 | 442.6 | 508.0 | — |
| | | Turbo CPU | 8 | 6.98 | 18.79 | 2.08 | 28.32 | 32.41 | 15.6× |
| | | Turbo CPU | 20 | 4.44 | 12.76 | 1.62 | 18.86 | 22.93 | 23.5× |

## Matched single-pass replay

Downsampled input, 4 m voxels, eight workers, Gauss–Newton on both paths. Whole-process `perf stat` counters include loading and initialization and are normalized per 20-frame repeat (one reference repeat; three Turbo repeats divided by three). P- and E-core totals use `perf` active-fraction weighting; cache events are from the P-core PMU.

| Metric | CPU single-pass reference | Turbo CPU | Reference / Turbo |
|---|---:|---:|---:|
| Frame p50 / p95 | 62.21 / 79.83 ms | 3.97–4.30 / 4.74–5.65 ms | 14.5–15.7× p50 |
| Registration TSC ticks / (source point × iteration) | 597.5 | 37.0 | 16.1× |
| Task clock | 8,955 ms | 796 ms | 11.3× |
| Instructions | 63.1 G | 3.43 G | 18.4× |
| Branches | 8.44 G | 0.50 G | 16.9× |
| Branch misses | 160.8 M | 29.3 M | 5.5× |
| L1d loads (P-core) | 25.91 G | 0.97 G | 26.7× |
| L1d load misses (P-core) | 1,324.5 M | 14.0 M | 94.6× |
| LLC loads (P-core) | 117.2 M | 7.80 M | 15.0× |
| LLC load misses (P-core) | 10.46 M | 3.13 M | 3.3× |

Ratios use the displayed counts. Registration ticks include frame-map construction and solve. Absolute branch and LLC misses fell, while total branches and LLC loads fell faster. These counters describe the combined implementation change. In separate Turbo runs on the same downsampled 4 m input, 20-worker GN reached 3.15 ms p50 and 28.5 registration ticks per source point per iteration; eight-worker LM reached 2.67 ms p50.

| Steady-state check | Stock CPU | Turbo CPU |
|---|---|---|
| Heap allocations per frame | >10,000 in the supplied measurement | 0 in the allocation-hook tests |
| GN poses across worker counts | Up to 1.41 mm apart | Bitwise identical at 1, 4, 8, and 20 workers |

## Baseline and numerical checks

- Stock CPU GICP builds a TBB correspondence vector each iteration, copies it into a `std::vector`, and traverses it again to assemble the normal equations. Turbo fuses the search and assembly, and reuses certified matches. The stock submap update also searches twice with the first search's neighbor slots still populated. With ten slots and sufficient candidates this can retain two copies of the five closest entries. The CUDA path uses a single pass.
- The [paper's GICP formulation, Eqs. (4)–(5)](https://arxiv.org/html/2606.26010v1#S3.SS1.SSS2), applies the Cauchy loss to the covariance-weighted residual. The released CPU and CUDA implementations derive the Cauchy weight from the Euclidean residual and apply precision separately in the normal equations. The replay follows the released solver.
- Across the four replay workloads, GN poses differed from the one-thread single-pass CPU reference by at most **0.935 mm / 0.0155 mrad**. Turbo pose exports and iteration counts were bitwise identical across 1, 4, 8, and 20 workers. The stock double-pass replay varied by up to 1.41 mm across worker counts.
- The 20-frame open-loop LM tests measure pose agreement and deviation from the recorded trajectory. Maximum translation differences from the one-thread CPU reference were 18.493 mm for GICP and 3.657 mm for ICP; the test bounds are 25 mm and 5 mm respectively, with rotation below 1 mrad. Reversing the CPU reference's accumulation order alone moved its GICP output by up to 82.811 mm in a separate replay.
- The warmed-up GICP GN and LM registration/update tests assert zero heap allocations at one and four workers. Separate allocation-hook checks cover `add_points` and nearest-neighbor search.

## Reproduce

Initialize the repository submodules recursively and provide the EDGAR replay fixture in `data/clouds`: `concat_00.bin` through `concat_19.bin` (16-byte PointXYZIRC records) and `map_poses.txt`. From the repository root:

```bash
cmake -S turbo_cpu -B turbo_cpu/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build turbo_cpu/build -j
ctest --test-dir turbo_cpu/build --output-on-failure
turbo_cpu/build/bench_far_lio_turbo --impl baseline_single --input ds --voxel 4 --threads 8 --repeats 1 --solver gn --max_time 1e9
turbo_cpu/build/bench_far_lio_turbo --impl turbo --input ds --voxel 4 --threads 8 --repeats 3 --solver gn --pass single --max_time 1e9
```

Use `--impl baseline` for the stock double-pass map or `--impl turbo --pass double` for its matched Turbo comparison. Use `--poses_out` to export poses and per-frame iterations.

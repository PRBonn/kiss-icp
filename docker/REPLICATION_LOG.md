---
venue: RAL
year: 2023
repo: PRBonn__kiss-icp
url: https://github.com/PRBonn/kiss-icp
commit: 1ffa7d7
paper: "KISS-ICP: In Defense of Point-to-Point ICP – Simple, Accurate, and Robust Registration If Done the Right Way"
languages: Python, C++
ros: none (ROS 2 wrapper in repo, not built)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/synthetic_demo.py, docker/fetch_kitti_raw_04.sh
base_image: python:3.11-slim-bookworm
gpu_required: "no"
data: downloaded KITTI raw 2011_09_30_drive_0016 (KITTI Odometry seq 04) + calib, 1.1 GB zip; synthetic fallback
demo: kiss_icp_pipeline (kitti_raw dataloader, default parameters, deskew on) on KITTI seq 04 (271 scans) evaluated against OXTS ground truth; without data, a synthetic 100-scan sequence
run_command: docker build -t osrr/prbonn__kiss-icp:demo . && docker/fetch_kitti_raw_04.sh <data> && docker run --rm -v <data>:/data:ro osrr/prbonn__kiss-icp:demo
result: success
result_detail: "KITTI seq 04 (271 scans): avg translational error 0.415 %, rot 0.002 deg/m, ATE 0.229 m, 63 Hz on CPU; synthetic 100 m: ATE 0.0037 m; pytest 1 passed"
fixes: pin scikit-build-core 0.7.1 and build with --no-build-isolation (pyproject cmake.minimum-version rejected by scikit-build-core >= 0.8); pipeline out_dir moved to a mktemp dir via --config yaml (PyYAML added)
image_size: 728 MB
build_minutes: 3
work_minutes: 30
date: "2026-12-13"
---

## Summary

KISS-ICP (point-to-point ICP LiDAR odometry) builds cleanly as a pip package with its C++ core in a
`python:3.11-slim-bookworm` image after pinning the build backend. The paper's own pipeline
(`kiss_icp_pipeline`, kitti_raw dataloader, default config with deskewing) was run on KITTI
Odometry sequence 04 (the 271-scan KITTI raw drive 2011_09_30_drive_0016) and evaluated with the
package's built-in metrics against the OXTS ground truth: 0.415 % average translational error,
63 Hz single-run CPU. A synthetic fallback runs without any download. Result: success.

## Repository

- `cpp/kiss_icp/`: C++ core (deskew/preprocessing, voxel hash map, robust point-to-point ICP,
  adaptive threshold); deps Eigen/Sophus/TBB/tsl-robin fetched by CMake.
- `python/`: `kiss-icp` 1.3.0 pip package (pybind11, scikit-build-core), CLI `kiss_icp_pipeline`,
  many dataloaders, metrics (KITTI relative error, ATE).
- `ros/`: ROS 2 wrapper node. `eval/`: notebooks for the paper tables (KITTI, KITTI raw, MulRan,
  Newer College); they need the full datasets.
- No Dockerfile upstream; tests are a single import test.

## Steps

1. Read README, `python/pyproject.toml`, `pipeline.py`, `datasets/kitti_raw.py`, `eval/kitti_raw.ipynb`.
   The full KITTI odometry velodyne set is 80 GB, so the smallest paper sequence with ground truth
   was chosen: seq 04 = KITTI raw 2011_09_30_drive_0016 (1.13 GB zip from the public S3 mirror,
   still online), plus `2011_09_30_calib.zip`.
2. First build: `pip install ./python` failed in the build-backend step:
   `ERROR: Use cmake.version instead of cmake.minimum-version with scikit-build-core >= 0.8`.
   Fix in the Dockerfile only: install `scikit-build-core==0.7.1`, `pybind11==2.13.6`,
   `pyproject-metadata`, `pathspec`, then `pip install --no-build-isolation "./python[test]" PyYAML`.
   Second build succeeded (~3 min, C++ deps fetched by CMake), `kiss_icp_pipeline --version` -> 1.3.0.
3. `docker/run_demo.sh`: pytest, then if `/data/2011_09_30` exists runs `kiss_icp_pipeline
   --dataloader kitti_raw --sequence 04` with a generated config whose `out_dir` is a `mktemp -d`
   directory (the default `./results` is relative to the cwd), parses `result_metrics.log`, PASS if
   translational error < 2 % (`KISS_ICP_MAX_TRANS_ERR`). Without data, runs
   `docker/synthetic_demo.py` (street-like synthetic world, 100 scans along a curved 100 m path,
   1 cm noise, `KissICP.register_frame`, ATE via the package's metric, PASS if < 0.2 m).
4. `docker/fetch_kitti_raw_04.sh <dir>` downloads both zips and extracts only velodyne + oxts.
5. Image runs as non-root user `kiss`; both demo variants ran with `-e NVIDIA_VISIBLE_DEVICES=void`.

## Result

KITTI raw seq 04 (`docker run --rm -v <data>:/data:ro osrr/prbonn__kiss-icp:demo`, ~6 s):

```
[demo] kiss-icp KISS-ICP Version: 1.3.0
1 passed in 0.13s
[demo] step 2: kiss_icp_pipeline on KITTI raw sequence 04 from /data
100%|##########| 271/271 [00:05<00:00, 52.54 frames/s]
|       Average Translation Error | 0.415 | %     |
|        Average Rotational Error | 0.002 | deg/m |
| Absolute Trajectory Error (ATE) | 0.229 | m     |
| Absolute Rotational Error (ARE) | 0.457 | rad   |
|               Average Frequency |  63   | Hz    |
|                 Average Runtime |  16   | ms    |
[demo] Average Translation Error = 0.415 % (threshold 2.0 %)
[demo] RESULT: PASS
```

Synthetic (`docker run --rm osrr/prbonn__kiss-icp:demo`):

```
[demo] no KITTI raw data in /data; step 2: synthetic sequence
[demo] synthetic sequence: 100 scans, 100.7 m path
[demo] ATE = 0.0037 m, ARE = 0.00038 rad, final drift = 0.0236 m
[demo] RESULT: PASS
```

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__kiss-icp.git
cd PRBonn__kiss-icp
docker build -t kiss-icp .
docker run --rm kiss-icp                                   # synthetic demo, no download
docker/fetch_kitti_raw_04.sh <data>                        # ~1.1 GB, KITTI raw seq 04 + calib
docker run --rm -v <data>:/data:ro kiss-icp                # paper data, prints RESULT: PASS/FAIL
```

## Limitations / notes

- Only sequence 04 (shortest, 271 scans, mostly straight) was run; the paper's full KITTI / MulRan /
  Newer College tables were not reproduced (datasets are tens of GB). The 0.415 % on seq 04 is in the
  sub-0.5 % range the paper reports for KISS-ICP on KITTI, but no per-sequence comparison against the
  paper's table was made.
- The ARE value (0.457 rad) printed by the package's own metric looks large next to the 0.002 deg/m
  relative rotational error; it is reported as printed, not investigated.
- The ROS 2 wrapper (`ros/`) was not built or tested. No GPU is used; everything is CPU only.
- The build fix (scikit-build-core pin) could also be fixed upstream by replacing
  `cmake.minimum-version` with `cmake.version` / `minimum-version` in `python/pyproject.toml`.
- KITTI data license: CC BY-NC-SA 3.0; not bundled.

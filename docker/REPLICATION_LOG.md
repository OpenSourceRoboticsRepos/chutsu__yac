---
venue: IROS
year: 2023
repo: chutsu__yac
url: https://github.com/chutsu/yac
commit: 61ec063
paper: Accurate and Interactive Visual-Inertial Sensor Calibration with Next-Best-View and Next-Best-Trajectory Suggestion
languages: C++ (Python plotting scripts, 1 MATLAB script)
ros: none for the demo (yac_ros nodes target ROS 1 Noetic, not built)
upstream_docker: Dockerfile broken (expired ROS apt key EXPKEYSIG F42ED6FBAB17C654; make deps then clones github.com/chutsu/apriltag, which is 404)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/apriltags_shim/build_apriltags.sh, docker/yac_euroc_demo.cpp, docker/compare_euroc.py, docker/run_demo.sh, docker/fetch_euroc_calib.sh, docker/remote_zip.py
base_image: ubuntu:20.04
gpu_required: "no"
data: downloaded EuRoC calibration sequences cam_april (559 MB zip) + imu_april (452 MB zip), range-extracted from the ETH Research Collection calibration_datasets.zip
demo: NBV/NBT unit tests (synthetic), then EuRoC cam_april stereo calibration batch vs NBV (held-out check on imu_april) and imu_april camera-IMU calibration, compared with the EuRoC reference and the paper
run_command: DOCKER_BUILDKIT=1 docker build --progress=plain -f docker/Dockerfile.demo -t osrr/chutsu__yac:demo . && docker/fetch_euroc_calib.sh /path/euroc && docker run --rm --cpus=3 --name osrr_yac -v /path/euroc:/data/euroc osrr/chutsu__yac:demo
result: success
result_detail: 7/7 NBV/NBT tests pass; EuRoC NBV keeps 127/1038 views, RMSE 0.459 px (batch 0.486), held-out 0.567 vs 0.582 px, fx within 0.4 px of reference; cam-IMU RMSE 0.582 px (paper 0.557, Kalibr 0.578), T_imu_cam0 off by 10 mm / 0.14 deg; 9/9 checks PASS
fixes: chutsu/apriltag deleted -> rebuilt Kaess/ETHZ AprilTags from the author's copy in chutsu/cartesian + AprilGridDetector shim; AprilTag3 pinned v3.3.0; missing libboost-dev; dead robotics.ethz.ch EuRoC URLs -> HTTP-range extraction from ETH Research Collection; own driver to set 3 threads and compare batch vs NBV; 3 broken/GUI upstream tests skipped
image_size: 1.65 GB
build_minutes: 5
work_minutes: 60
date: "2026-12-06"
---

## Summary

yac (branch `iros2023`) builds and runs headless on CPU in an Ubuntu 20.04 image. The checkout does contain the
paper's contribution even though the README only lists camera intrinsics, stereo and mocap:

- NBV: `calib_nbv.*` and `calib_camera_t::_solve_nbv` / `find_nbv`, with info-gain view selection.
- NBT: `calib_nbt.*` and `calib_sim.*`, with Lissajous trajectories, simulation and `nbt_eval` / `nbt_find`.
- Camera-IMU calibration: `calib_vi.*`, with time delay.
- The interactive ROS 1 nodes: `yac_ros/src/nodes/calib_nbv_node`, `calib_nbt_rt_node`.

The interactive, live-sensor part (RealSense D435i, rviz guidance, the 16-user study) cannot be replicated without
the hardware. The demo runs the offline parts of the paper:

- the NBV/NBT unit tests;
- the EuRoC offline calibration experiment (Sec. VIII), with batch and NBV stereo camera calibration side by side,
  followed by the camera-IMU stage.

The numbers are close to the paper's:

| | Camera stage RMSE | Camera-IMU stage RMSE |
|---|---|---|
| Paper | 0.6042 px | 0.5569 px |
| Kalibr, as reported in the paper | 0.6087 px | 0.5775 px |
| This replication | 0.459 px (NBV, 127 views) | 0.582 px |

The paper's camera RMSE is likely computed over a different view set, so that comparison is approximate. Against the
EuRoC reference, NBV gives better intrinsics than batch with all 1038 views: fx is off by 0.41 px for NBV and
1.28 px for batch. NBV also gives a lower held-out error on imu_april: 0.567 px against 0.582 px. The estimated
camera-IMU extrinsics are 10 mm and 0.14 deg from the EuRoC reference.

## Repository

- C++17 library `yac/lib`, munit tests in `yac/tests`, demos in `yac/demo`.
- ROS 1 package `yac_ros`, used for the interactive tool and the RealSense / mocap recording.
- Dependencies: Ceres, Eigen, SuiteSparse, OpenCV, yaml-cpp, TBB, the Kaess AprilTags C++ library and AprilTag 3,
  installed by `deps/scripts` into `/opt/yac`.
- The upstream `Dockerfile` (`ros:noetic-perception-focal`) clones the repo from GitHub, checks out `iros2023`,
  runs `make deps` and `make lib`, and then builds `yac_ros` + `rs4se` with catkin.
- Tests that need real data expect EuRoC `cam_april` / `imu_april` under `/data/euroc` or
  `build/test_data/calib/...`. The download script points at the defunct `robotics.ethz.ch` server.

## Steps

1. **Read the code.** Read the README, Makefile, deps scripts, CMakeLists, demos and tests. Confirmed that the NBV,
   NBT and VI modules are present. Got the paper text (arXiv 2309.14514) and checked the EuRoC RMSE numbers with
   pdftotext.
2. **Data.** The `robotics.ethz.ch/~asl-datasets` URLs are dead. EuRoC now lives in the ETH Research Collection
   (DOI 10.3929/ethz-b-000690084), and I found the `calibration_datasets.zip` bitstream (4.4 GB) through the DSpace
   REST API. `docker/fetch_euroc_calib.sh` + `remote_zip.py` (reused from earlier EuRoC replications) extract only
   the inner `cam_april.zip` (559 MB) and `imu_april.zip` (452 MB) with HTTP range requests. This took about 7 min.
3. **Upstream Dockerfile.** I built it with the legacy builder and `--cpuset-cpus 0-2`. It fails at the catkin-tools
   step:
   ```
   Err:6 http://packages.ros.org/ros/ubuntu focal InRelease
     The following signatures were invalid: EXPKEYSIG F42ED6FBAB17C654 Open Robotics
   ```
   Even with a fixed key, the next step, `make deps`, would fail as described in step 4. Its intermediate images
   were removed.
4. **Own image `docker/Dockerfile.demo`.**
   - Base: `ubuntu:20.04` plus the apt dependencies (the deps scripts are 20.04-only).
   - First build failure: `git clone https://github.com/chutsu/apriltag` fails with `could not read Username`. The
     repository has been deleted (GitHub API 404, and Software Heritage only has the older 2019 `chutsu/apriltags`,
     which has no `AprilGridDetector`). yac needs `<AprilTags/TagDetector.h>`, `libapriltags.a` and a
     const-callable `AprilTags::AprilGridDetector::extractTags`.
   - Fix: `docker/apriltags_shim/build_apriltags.sh`.
     - It sparse-checks out the same author's vendored copy of the Kaess/ETHZ (Kalibr `ethz_apriltag2`) detector,
       `chutsu/cartesian@9294852`, `deps/src/ethz_apriltag`.
     - It renames the namespace and include directory to `AprilTags` and appends an `AprilGridDetector` wrapper:
       36h11 family, black border 2, which is Kalibr's AprilGrid setting.
     - The first attempt failed with `--filter can only be used when extensions.partialClone is set` on git 2.25;
       fixed by setting that config.
   - AprilTag 3 is pinned to v3.3.0.
   - Next failure: `calib_loss.cpp: fatal error: boost/math/distributions/chi_squared.hpp`. Added `libboost-dev`.
     In the upstream ROS image, Boost comes in through `ros-perception`.
   - yac is built Release with `make -j3`. Build time: about 2 min apt + 1.7 min yac (cached rebuilds take seconds).
5. **Synthetic tests.**
   - `test_calib_nbv`: 3 targets pass. `test_nbv_draw` is skipped because it calls `cv::imshow` and `waitKey(0)`.
   - `test_calib_nbt`: 4 targets pass, including `test_nbt_eval` and `test_nbt_find`.
   - Two upstream tests are broken and skipped:
     - `test_lissajous_traj` constructs a trajectory of type `"figure8"`, which `lissajous_traj_t` no longer accepts,
       and throws "Implementation Error!".
     - `test_simulate_imu` fails its own re-integration tolerance check `ddeg < 0.01`.
6. **EuRoC driver `docker/yac_euroc_demo.cpp`.** It is compiled against the installed libyac. It follows
   `demo/calib_euroc.cpp`, which hard-codes `max_num_threads = 8`, and adds a 3-thread setting and a batch
   comparison:
   - AprilGrid detection, cached in `mav0/grid0`;
   - `calib_camera_t::solve()` with `enable_nbv=false` (batch) and `true` (NBV, default settings, info-gain
     threshold 0.2);
   - `inspect()` of each camera calibration on the imu_april detections, as a held-out check;
   - `calib_vi_t` camera-IMU calibration seeded with the NBV camera result, exactly as `calib_euroc.cpp` does.

   `docker/compare_euroc.py` compares the results with the EuRoC reference intrinsics and `T_BS`, and with the
   paper's RMSE values.
7. **Runs.** Ran the driver once, then ran the full default `docker run`. The results of the two runs are identical,
   because the NBV ordering is deterministic (`enable_shuffle_views=false`).

## Result

Full default run: `docker run --rm --cpus=3 ... osrr/chutsu__yac:demo`, wall time 21 min. Host load average was
about 14.9 at the start and 9.3 at the end. This is CPU only (the GPU is down and not needed).

```
[demo] test test_calib_nbv   test_calib_target_origin     PASS (0.1 s)
[demo] test test_calib_nbv   test_calib_init_poses        PASS (0.1 s)
[demo] test test_calib_nbv   test_calib_nbv_poses         PASS (0.1 s)
[demo] test test_calib_nbt   test_nbt_lissajous_trajs     PASS (0.2 s)
[demo] test test_calib_nbt   test_simulate_cameras        PASS (0.2 s)
[demo] test test_calib_nbt   test_nbt_eval                PASS (1.8 s)
[demo] test test_calib_nbt   test_nbt_find                PASS (3.6 s)
         traj_idx: 0 info_k: 0.000000 info_kp1: -116.957139 info_gain: 58.478570
         ...  (8 Lissajous candidates, best = 0)          [NBT Find]: 3.0886s
[demo] batch: 34.3 s, 1038 views, train RMSE 0.4857 px, held-out (imu_april) RMSE 0.5815 px
[demo] nbv: 1195.6 s, 127 views, train RMSE 0.4592 px, held-out (imu_april) RMSE 0.5672 px
[demo] camera-IMU: 17.8 s, 1399 views, RMSE 0.5818 px, time delay 0.000 ms
mode   views  time[s]  RMSE[px]  heldout   dfx0   dfy0   dcx0   dcy0   dfx1   dcx1  base[mm]  dB[mm] dR[deg]
batch   1038     34.3    0.4857   0.5815   1.28   1.41   0.66  -3.46   0.96  -1.44    109.96    0.23   0.259
nbv      127   1195.6    0.4592   0.5672   0.41   0.85   1.82  -2.14   0.51  -0.40    109.76    0.35   0.259
reference baseline = 110.08 mm
paper (Sec. VIII): camera stage RMSE 0.6042 px (Kalibr 0.6087 px)
T_imu_cam0 error vs EuRoC: 10.38 mm, 0.137 deg; T_imu_cam1: 10.33 mm, 0.299 deg
paper (Sec. VIII): camera-IMU stage RMSE 0.5569 px (Kalibr 0.5775 px)
[demo] CHECK PASS: ... (9 of 9)
[demo] RESULT: PASS
```

AprilGrid detection (first run only, about 2900 + 2900 images): 79 s.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/chutsu__yac.git
cd chutsu__yac
DOCKER_BUILDKIT=1 docker build --progress=plain -f docker/Dockerfile.demo -t osrr/chutsu__yac:demo .
docker/fetch_euroc_calib.sh /data/ecervera/replication_scratch/chutsu__yac/euroc     # ~1 GB
docker run --rm --cpus=3 --name osrr_yac -v /data/ecervera/replication_scratch/chutsu__yac/euroc:/data/euroc osrr/chutsu__yac:demo
# synthetic tests only (seconds):
docker run --rm --cpus=3 -e YAC_DEMO_SKIP_EUROC=1 osrr/chutsu__yac:demo
```

The data mount must be writable, because grid detections are cached in `<seq>/mav0/grid0`; the files are owned by
root. Build log: `/data/ecervera/replication_scratch/chutsu__yac/build.log`. Demo log: `demo_run.log` in the same
folder.

## Limitations / notes

- **Not replicated:**
  - the interactive part of the paper: live NBV/NBT guidance with a RealSense D435i, rviz, ROS nodes in `yac_ros`
    (not built);
  - the 16-participant user study (time 381 s vs 455 s, time delay 3.07 vs 4.81 ms);
  - the ORB-SLAM3 ATE comparisons (Figs. 7-9).
- **NBT** is exercised only on synthetic data (unit tests). The paper reports no numeric NBT results to compare with.
- **NBV is slow offline.** It took 1196 s on 3 CPUs against 34 s for batch, because it evaluates the information
  gain for every one of the 1038 candidate views in sequence. In the paper it runs incrementally during data
  capture.
- **Time delay.** The camera-IMU stage estimated a time delay of 0.000 ms, printed to µs precision. The paper cites
  about 7 µs for EuRoC, which is hardware-synchronised, so this is plausible but not distinguishable.
- **Extrinsics.** The camera-IMU translation differs from the EuRoC (Kalibr) reference by about 10 mm, mostly in z.
  There is no ground truth, and the paper does not report an extrinsic error.
- **AprilTags substitute.** The Kaess AprilTags library is a reconstruction (the author's own vendored copy, plus a
  small wrapper), not the deleted `chutsu/apriltag` fork. The exact modifications in that fork are unknown;
  detection rates (1038/1450 frames) look normal.
- **Skipped upstream tests:** `test_lissajous_traj`, `test_simulate_imu` and `test_nbv_draw`.

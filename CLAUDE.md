# CLAUDE.md

## What this is

**yac** (Yet Another Calibrator), branch `iros2023`: the code of Choi, Xu, Leutenegger, "Accurate and
Interactive Visual-Inertial Sensor Calibration with Next-Best-View and Next-Best-Trajectory Suggestion",
IROS 2023. A C++17 library (`yac/lib`) for multi-camera intrinsics/extrinsics, camera-IMU extrinsics and
time-delay calibration with an AprilGrid target, plus:

- **NBV** (next-best-view, `calib_nbv.*`, `calib_camera_t::_solve_nbv`, `find_nbv`): views are only kept
  if their Shannon information gain exceeds `info_gain_threshold` (0.2, as in Kalibr); candidate NBV poses
  are generated around the target and ranked by info gain.
- **NBT** (next-best-trajectory, `calib_nbt.*`, `calib_sim.*`): Lissajous candidate trajectories in front
  of the target, simulated IMU/camera measurements, information gain of each trajectory for the camera-IMU
  calibration (`nbt_eval`, `nbt_find`).
- ROS 1 (Noetic) nodes in `yac_ros/` for the interactive tool (live RealSense D435i, rviz overlays,
  `calib_nbv_node`, `calib_nbt_rt_node`, mocap calibration). Not needed for the library.

README only mentions camera intrinsics/stereo/mocap, but the NBV, NBT and camera-IMU parts are all in this
checkout.

## Build (native)

`make deps` (deps/scripts, Ubuntu 20.04 only: apt Eigen, SuiteSparse, Ceres 1.14, OpenCV 4.2, yaml-cpp;
git-built AprilTags into `/opt/yac`), `make lib` (CMake in `build/`, installs `libyac.so`, headers and demo
binaries to `/opt/yac`), `make release` (catkin build of `yac_ros`). `make tests` runs the munit tests
from `build/`; a single test: `./test_calib_nbt --target test_nbt_find`.

Tests and demos that use real data expect EuRoC calibration sequences in ASL format:
`/data/euroc/{cam_april,imu_april}/mav0/...` (`demo/calib_euroc.cpp`, `test_calib_residuals`) or under
`build/test_data/calib/{cam_april,imu_april}/mav0` (`test_calib_camera`, `test_calib_vi`, `test_solver`).

## Architecture

- `lib/util/`: math, config (yaml), AprilGrid detection (`aprilgrid.cpp`: Kaess AprilTags by default,
  AprilTag 3 optional), timeline of camera/IMU events, EuRoC loaders.
- `lib/calib_params.*`, `calib_residuals.*`, `calib_loss.*`, `solver.*`: parameter blocks, reprojection /
  IMU / marginalisation residuals (Ceres), own Gauss-Newton solver.
- `lib/calib_camera.*`: camera calibrator (`solve()` = batch or NBV; `inspect()` validation on other data).
- `lib/calib_vi.*`: camera-IMU calibrator (sliding window, marginalisation, time delay).
- `lib/calib_nbv.*`, `lib/calib_nbt.*`, `lib/calib_sim.*`: NBV poses, NBT trajectories and simulation.
- `demo/`: `calib_camera <config> <data>`, `calib_vi <config> <data>`, `calib_euroc` (hard-coded paths).

## Docker (replication)

Upstream `Dockerfile` clones the repo from GitHub and runs `make deps`, which fails: the AprilTags
dependency `github.com/chutsu/apriltag` no longer exists (git asks for credentials). The replication image:

```
DOCKER_BUILDKIT=1 docker build --progress=plain -f docker/Dockerfile.demo -t osrr/chutsu__yac:demo .
docker/fetch_euroc_calib.sh /path/to/euroc            # cam_april + imu_april, ~1 GB from ETH Research Collection
docker run --rm --cpus=3 --name osrr_yac -v /path/to/euroc:/data/euroc osrr/chutsu__yac:demo
docker run --rm --cpus=3 -e YAC_DEMO_SKIP_EUROC=1 osrr/chutsu__yac:demo   # synthetic tests only
```

- `docker/Dockerfile.demo`: Ubuntu 20.04, apt deps (+ libboost-dev), AprilTags rebuilt by
  `docker/apriltags_shim/build_apriltags.sh` (author's own copy of the Kaess/ETHZ detector from
  `chutsu/cartesian`, namespace renamed to `AprilTags`, plus an `AprilGridDetector` wrapper), AprilTag 3
  pinned to v3.3.0, yac built with `make -j3`.
- `docker/yac_euroc_demo.cpp`: replication driver (AprilGrid detection, batch vs NBV stereo calibration on
  cam_april with held-out validation on imu_april, camera-IMU calibration on imu_april).
- `docker/compare_euroc.py`: compares with the EuRoC reference calibration and the paper's RMSE numbers.
- `docker/run_demo.sh`: default CMD; prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_euroc_calib.sh` + `docker/remote_zip.py`: HTTP-range extraction of the two inner zips from
  the 4.4 GB `calibration_datasets.zip` (the old robotics.ethz.ch server is gone).

Known upstream test issues: `test_lissajous_traj` uses an unknown trajectory type ("figure8") and throws;
`test_simulate_imu` fails its rotation re-integration tolerance; `test_nbv_draw` needs a display.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/chutsu__yac:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/chutsu__yac:demo osrr/chutsu__yac:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).

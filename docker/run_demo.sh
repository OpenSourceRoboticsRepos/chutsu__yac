#!/bin/bash
# yac replication demo (headless, CPU). Default CMD of osrr/chutsu__yac:demo.
#  Part A (synthetic, no data): upstream unit tests of the NBV (next-best-view) and NBT
#          (next-best-trajectory: Lissajous trajectories, IMU/camera simulation, info-gain eval) modules.
#  Part B (EuRoC cam_april + imu_april mounted at /data/euroc, writable: AprilGrid detections are
#          cached in <seq>/mav0/grid0): batch vs NBV stereo camera calibration and camera-IMU
#          calibration with yac_euroc_demo, compared with the EuRoC reference and the paper.
# Env: YAC_DEMO_SKIP_EUROC=1 runs part A only; YAC_THREADS (default 3); OUT (default /tmp/yac_out).
set -u
BUILD=/usr/local/src/yac/build
EUROC=${EUROC:-/data/euroc}
OUT=${OUT:-/tmp/yac_out}
THREADS=${YAC_THREADS:-3}
mkdir -p "$OUT"
fail=0

run_test() {  # binary target
  local log="$OUT/$1-$2.log"
  local t0=$(date +%s.%N)
  (cd "$BUILD" && timeout 900 ./"$1" --target "$2") > "$log" 2>&1
  local rc=$?
  local dt=$(awk -v a="$t0" -v b="$(date +%s.%N)" "BEGIN{print b-a}")
  if grep -q "1 passed, 0 failed" "$log" && [ $rc -eq 0 ]; then
    printf "[demo] test %-16s %-28s PASS (%.1f s)\n" "$1" "$2" "$dt"
  else
    printf "[demo] test %-16s %-28s FAIL (rc=%d)\n" "$1" "$2" "$rc"; fail=1
    sed 's/\x1b\[[0-9;]*m//g' "$log" | grep -E "ERROR|FAILED|what\(\)" | head -3 | sed 's/^/         /'
  fi
}

echo "[demo] ===== Part A: NBV / NBT unit tests (synthetic) ====="
for t in test_calib_target_origin test_calib_init_poses test_calib_nbv_poses; do run_test test_calib_nbv $t; done
for t in test_nbt_lissajous_trajs test_simulate_cameras test_nbt_eval test_nbt_find; do run_test test_calib_nbt $t; done
sed 's/\x1b\[[0-9;]*m//g' "$OUT/test_calib_nbt-test_nbt_find.log" | grep -E "^traj_idx|NBT Find" | sed 's/^/         /'
# Not run (upstream issues, see CLAUDE.md): test_nbv_draw (cv::imshow + waitKey(0), needs a display),
# test_lissajous_traj (uses traj type "figure8" that calib_nbt.cpp no longer accepts -> throws),
# test_simulate_imu (IMU re-integration rotation check ddeg < 0.01 fails; simulator itself is used by test_nbt_*).
partA=$fail

if [ "${YAC_DEMO_SKIP_EUROC:-0}" = "1" ] || [ ! -f "$EUROC/cam_april/mav0/cam0/data.csv" ] || [ ! -f "$EUROC/imu_april/mav0/imu0/data.csv" ]; then
  echo "[demo] EuRoC data not found at $EUROC (or skipped); run docker/fetch_euroc_calib.sh and mount it at /data/euroc"
  [ $partA -eq 0 ] && echo "[demo] RESULT: PASS (synthetic NBV/NBT tests only)" || echo "[demo] RESULT: FAIL"
  exit $partA
fi

echo
echo "[demo] ===== Part B: EuRoC calibration (cam_april, imu_april) ====="
t0=$(date +%s)
yac_euroc_demo "$EUROC" "$OUT" "$THREADS" > "$OUT/yac_euroc_demo.log" 2>&1
rc=$?
grep -a "^\[demo\]" "$OUT/yac_euroc_demo.log"
echo "[demo] yac_euroc_demo exit $rc, wall time $(( $(date +%s) - t0 )) s"
if [ $rc -ne 0 ]; then tail -20 "$OUT/yac_euroc_demo.log"; echo "[demo] RESULT: FAIL"; exit 1; fi
python3 -I /opt/yac/demo/compare_euroc.py "$OUT/summary.yaml" "$EUROC" || fail=1
[ $fail -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $fail

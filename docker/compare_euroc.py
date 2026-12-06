#!/usr/bin/env python3
"""Compare yac EuRoC calibration (summary.yaml written by yac_euroc_demo) against the EuRoC
reference calibration (the dataset's Kalibr-based sensor.yaml values) and the paper's numbers.
usage: compare_euroc.py <summary.yaml> <euroc_dir>   -> prints a table and "[demo] CHECK ..." lines,
exit code 0 if all checks pass."""
import sys
import numpy as np
import yaml

S = yaml.safe_load(open(sys.argv[1]))
root = sys.argv[2]

# EuRoC reference (sensor.yaml of the EuRoC MAV sequences; calibration-sequence sensor.yaml has T_BS only)
REF = {
    "cam0": [458.654, 457.296, 367.215, 248.375, -0.28340811, 0.07395907, 0.00019359, 1.76187114e-05],
    "cam1": [457.587, 456.134, 379.999, 255.238, -0.28368365, 0.07451284, -0.00010473, -3.555e-05],
}


def T_BS(cam):
    d = yaml.safe_load(open(f"{root}/imu_april/mav0/{cam}/sensor.yaml"))["T_BS"]["data"]
    return np.array(d).reshape(4, 4)


T_S_C0_ref, T_S_C1_ref = T_BS("cam0"), T_BS("cam1")
T_C0C1_ref = np.linalg.inv(T_S_C0_ref) @ T_S_C1_ref


def M(key):
    return np.array(S[key]).reshape(4, 4)


def tf_err(T, Tref):
    dt = np.linalg.norm(T[:3, 3] - Tref[:3, 3]) * 1e3
    dR = T[:3, :3].T @ Tref[:3, :3]
    ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
    return dt, ang


PAPER = {"cam_rmse": 0.6042, "cam_rmse_kalibr": 0.6087, "vi_rmse": 0.5569, "vi_rmse_kalibr": 0.5775}
checks = []


def check(name, ok, detail):
    checks.append(ok)
    print(f"[demo] CHECK {'PASS' if ok else 'FAIL'}: {name}: {detail}")


print("\n=== EuRoC cam_april stereo camera calibration (pinhole-radtan4) ===")
print(f"AprilGrid detection: {S['detect_s']} s; cam0 {S['cam_april_cam0_detected']}/{S['cam_april_cam0_frames']} frames, "
      f"cam1 {S['cam_april_cam1_detected']}/{S['cam_april_cam1_frames']} frames with a grid")
print(f"{'mode':6s} {'views':>5s} {'time[s]':>8s} {'RMSE[px]':>9s} {'heldout':>8s} {'dfx0':>6s} {'dfy0':>6s} {'dcx0':>6s} "
      f"{'dcy0':>6s} {'dfx1':>6s} {'dcx1':>6s} {'base[mm]':>9s} {'dB[mm]':>7s} {'dR[deg]':>7s}")
r0 = np.array(REF["cam0"])
r1 = np.array(REF["cam1"])
for m in ("batch", "nbv"):
    c0 = np.array(S[f"{m}_cam0"])
    c1 = np.array(S[f"{m}_cam1"])
    dt, ang = tf_err(M(f"{m}_T_C0C1"), T_C0C1_ref)
    base = np.linalg.norm(M(f"{m}_T_C0C1")[:3, 3]) * 1e3
    print(f"{m:6s} {S[m+'_nb_views']:5d} {S[m+'_solve_s']:8.1f} {S[m+'_rmse_px']:9.4f} {S[m+'_valid_rmse_px']:8.4f} "
          f"{c0[0]-r0[0]:6.2f} {c0[1]-r0[1]:6.2f} {c0[2]-r0[2]:6.2f} {c0[3]-r0[3]:6.2f} {c1[0]-r1[0]:6.2f} {c1[2]-r1[2]:6.2f} "
          f"{base:9.2f} {dt:7.2f} {ang:7.3f}")
    print(f"       cam0 = {np.round(c0, 5).tolist()}\n       cam1 = {np.round(c1, 5).tolist()}")
print(f"reference cam0 = {REF['cam0']}\nreference cam1 = {REF['cam1']}\n"
      f"reference baseline = {np.linalg.norm(T_C0C1_ref[:3, 3]) * 1e3:.2f} mm")
print("(heldout = RMSE of the calibrated cameras on the imu_april AprilGrid detections, poses re-estimated per frame)")
print(f"paper (Sec. VIII): camera stage RMSE {PAPER['cam_rmse']} px (Kalibr {PAPER['cam_rmse_kalibr']} px)")

for m in ("batch", "nbv"):
    c0 = np.array(S[f"{m}_cam0"])
    check(f"{m} camera RMSE < 1 px", S[m + "_rmse_px"] < 1.0, f"{S[m+'_rmse_px']:.4f} px")
    check(f"{m} cam0 focal within 1% of EuRoC reference", abs(c0[0] - r0[0]) / r0[0] < 0.01, f"fx {c0[0]:.2f} vs {r0[0]}")
    dt, ang = tf_err(M(f"{m}_T_C0C1"), T_C0C1_ref)
    check(f"{m} stereo extrinsics vs reference", dt < 5.0 and ang < 0.5, f"{dt:.2f} mm, {ang:.3f} deg")
check("NBV keeps fewer views than batch", S["nbv_nb_views"] < S["batch_nb_views"],
      f"{S['nbv_nb_views']} vs {S['batch_nb_views']}")

print("\n=== EuRoC imu_april camera-IMU calibration ===")
dt0, a0 = tf_err(M("vi_T_S_C0"), T_S_C0_ref)
dt1, a1 = tf_err(M("vi_T_S_C1"), T_S_C1_ref)
print(f"views {S['vi_nb_views']}, solve {S['vi_solve_s']} s, RMSE {S['vi_rmse_px']:.4f} px, "
      f"time delay {S['vi_time_delay_s'] * 1e3:.3f} ms")
print(f"T_imu_cam0 error vs EuRoC: {dt0:.2f} mm, {a0:.3f} deg; T_imu_cam1: {dt1:.2f} mm, {a1:.3f} deg")
print(f"estimated T_imu_cam0 =\n{np.round(M('vi_T_S_C0'), 5)}\nreference T_imu_cam0 =\n{np.round(T_S_C0_ref, 5)}")
print(f"paper (Sec. VIII): camera-IMU stage RMSE {PAPER['vi_rmse']} px (Kalibr {PAPER['vi_rmse_kalibr']} px)")
check("camera-IMU RMSE < 1 px", S["vi_rmse_px"] < 1.0, f"{S['vi_rmse_px']:.4f} px")
check("T_imu_cam0 vs EuRoC reference", dt0 < 20.0 and a0 < 1.0, f"{dt0:.2f} mm, {a0:.3f} deg")
sys.exit(0 if all(checks) else 1)

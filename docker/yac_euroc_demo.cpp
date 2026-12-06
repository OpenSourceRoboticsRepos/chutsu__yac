// Replication driver (not upstream): EuRoC cam_april / imu_april calibration with libyac.
//   1. AprilGrid detection (cached in <seq>/mav0/grid0)
//   2. Stereo camera calibration on cam_april twice: batch (all views) and NBV (info-gain view
//      selection, the paper's method; same settings as yac/demo/calib_euroc.cpp)
//      Both are validated on the held-out imu_april detections (calib_camera_t::inspect).
//   3. Camera-IMU calibration on imu_april from the NBV camera result (as in calib_euroc.cpp)
// Writes <out>/summary.yaml (flat key: value) and yac's own result files.
#include <chrono>
#include "calib_camera.hpp"
#include "calib_vi.hpp"

using namespace yac;

static double now_s() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static std::map<int, aprilgrids_t> detect(const calib_target_t &target, const std::string &seq) {
  std::map<int, std::string> cam_paths;
  cam_paths[0] = seq + "/mav0/cam0/data";
  cam_paths[1] = seq + "/mav0/cam1/data";
  return calib_data_preprocess(target, cam_paths, seq + "/mav0/grid0");
}

static void put_vec(FILE *f, const std::string &k, const vecx_t &v) {
  fprintf(f, "%s: [", k.c_str());
  for (long i = 0; i < v.size(); i++) fprintf(f, "%s%.9f", i ? ", " : "", v(i));
  fprintf(f, "]\n");
}
static void put_mat(FILE *f, const std::string &k, const mat4_t &T) {
  fprintf(f, "%s: [", k.c_str());
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++) fprintf(f, "%s%.9f", (r || c) ? ", " : "", T(r, c));
  fprintf(f, "]\n");
}

int main(int argc, char *argv[]) {
  if (argc < 3) {
    printf("usage: %s <euroc_dir with cam_april/ imu_april/> <out_dir> [threads]\n", argv[0]);
    return -1;
  }
  const std::string root = argv[1];
  const std::string out = argv[2];
  const int threads = (argc > 3) ? atoi(argv[3]) : 3;
  const calib_target_t target{"aprilgrid", 6, 6, 0.088, 0.3};
  const int cam_res[2] = {752, 480};
  FILE *S = fopen((out + "/summary.yaml").c_str(), "w");

  // 1. Detection
  double t0 = now_s();
  const auto cam_grids = detect(target, root + "/cam_april");
  const auto imu_grids = detect(target, root + "/imu_april");
  fprintf(S, "detect_s: %.1f\n", now_s() - t0);
  for (int k = 0; k < 2; k++) {
    int n = 0;
    for (const auto &g : cam_grids.at(k)) n += g.detected;
    fprintf(S, "cam_april_cam%d_frames: %zu\ncam_april_cam%d_detected: %d\n", k, cam_grids.at(k).size(), k, n);
  }

  // 2. Camera calibration: batch vs NBV
  std::string nbv_results = out + "/calib_camera-nbv.yaml";
  for (const std::string mode : {"batch", "nbv"}) {
    printf("\n[demo] ===== camera calibration (%s) =====\n", mode.c_str());
    calib_camera_t calib{target};
    calib.verbose = false;
    calib.max_num_threads = threads;
    calib.enable_nbv = (mode == "nbv");
    calib.add_camera_data(cam_grids);
    calib.add_camera(0, cam_res, "pinhole", "radtan4");
    calib.add_camera(1, cam_res, "pinhole", "radtan4");
    t0 = now_s();
    calib.solve();
    const double dt = now_s() - t0;
    const auto errs = calib.get_all_reproj_errors();
    calib.verbose = true;
    const real_t valid_rmse = calib.inspect(imu_grids);
    calib.save_results(out + "/calib_camera-" + mode + ".yaml");
    fprintf(S, "%s_solve_s: %.1f\n%s_nb_views: %d\n%s_rmse_px: %.4f\n%s_valid_rmse_px: %.4f\n",
            mode.c_str(), dt, mode.c_str(), calib.nb_views(), mode.c_str(), rmse(errs),
            mode.c_str(), valid_rmse);
    put_vec(S, mode + "_cam0", calib.get_camera_params(0));
    put_vec(S, mode + "_cam1", calib.get_camera_params(1));
    put_mat(S, mode + "_T_C0C1", tf_inv(calib.get_camera_extrinsics(0)) * calib.get_camera_extrinsics(1));
    printf("[demo] %s: %.1f s, %d views, train RMSE %.4f px, held-out (imu_april) RMSE %.4f px\n",
           mode.c_str(), dt, calib.nb_views(), rmse(errs), valid_rmse);
    fflush(S);
  }

  // 3. Camera-IMU calibration (NBV camera result as input, as in calib_euroc.cpp)
  printf("\n[demo] ===== camera-IMU calibration (imu_april) =====\n");
  config_t config{nbv_results};
  calib_vi_t vi{target};
  vi.verbose = false;
  vi.max_num_threads = threads;
  imu_params_t imu_params;
  imu_params.rate = 200.0;
  imu_params.a_max = 160.0;
  imu_params.g_max = 10.0;
  imu_params.sigma_a_c = 0.002;
  imu_params.sigma_g_c = 1.6968e-04;
  imu_params.sigma_aw_c = 0.003;
  imu_params.sigma_gw_c = 1.9393e-05;
  imu_params.sigma_bg = 0.0;
  imu_params.sigma_ba = 0.0;
  imu_params.g = 9.81;
  vi.add_imu(imu_params, I(4));
  for (int cam_idx = 0; cam_idx < 2; cam_idx++) {
    const std::string cs = "cam" + std::to_string(cam_idx);
    veci2_t res;
    std::string pm, dm;
    vecx_t k, d;
    mat4_t T_C0Ci = I(4);
    parse(config, cs + ".resolution", res);
    parse(config, cs + ".proj_model", pm);
    parse(config, cs + ".dist_model", dm);
    parse(config, cs + ".proj_params", k);
    parse(config, cs + ".dist_params", d);
    if (cam_idx) parse(config, "T_cam0_" + cs, T_C0Ci);
    vi.add_camera(cam_idx, res.data(), pm, dm, k, d, T_C0Ci, true, true);
  }
  timeline_t timeline;
  for (const auto &[cam_idx, grids] : imu_grids)
    for (const auto &g : grids) timeline.add(g.timestamp, cam_idx, g);
  timestamps_t imu_ts;
  vec3s_t acc, gyr;
  load_imu_data(root + "/imu_april/mav0/imu0/data.csv", imu_ts, acc, gyr);
  for (size_t i = 0; i < imu_ts.size(); i++) timeline.add(imu_ts[i], acc[i], gyr[i]);
  for (const auto &ts : timeline.timestamps) {
    const auto kv = timeline.data.equal_range(ts);
    for (auto it = kv.first; it != kv.second; it++) {
      if (auto ge = dynamic_cast<aprilgrid_event_t *>(it->second)) vi.add_measurement(ge->cam_idx, ge->grid);
      if (auto ie = dynamic_cast<imu_event_t *>(it->second)) vi.add_measurement(ie->ts, ie->acc, ie->gyr);
    }
  }
  t0 = now_s();
  vi.solve();
  const double dt = now_s() - t0;
  vi.save_results(out + "/calib_imu.yaml");
  std::vector<real_t> all;
  for (const auto &[ci, e] : vi.get_reproj_errors()) extend(all, e);
  const mat4_t T_C0S = vi.get_imu_extrinsics();  // body frame = cam0
  fprintf(S, "vi_solve_s: %.1f\nvi_nb_views: %d\nvi_rmse_px: %.4f\nvi_time_delay_s: %.9f\n", dt,
          vi.nb_views(), rmse(all), vi.get_imucam_time_delay());
  put_mat(S, "vi_T_S_C0", tf_inv(T_C0S));
  put_mat(S, "vi_T_S_C1", tf_inv(T_C0S) * vi.get_camera_extrinsics(1));
  printf("[demo] camera-IMU: %.1f s, %d views, RMSE %.4f px, time delay %.3f ms\n", dt, vi.nb_views(),
         rmse(all), 1e3 * vi.get_imucam_time_delay());
  fclose(S);
  return 0;
}

#pragma once
// Cấu hình đọc từ pi/config/slam.yaml (xem SLAM-DESIGN.md mục 6).
// Mọi giá trị TBD có mặc định hợp lý; dùng mặc định thì có cảnh báo trong `warnings`.
#include <string>
#include <vector>

namespace slam {

struct RobotCfg {
  double wheel_diameter = 0.065;
  double wheel_base = 0.17;
  int steps_per_rev = 200;
  int microsteps = 16;
  double body_radius = 0.11;   // m: nửa bề rộng lớn nhất (mép ngoài hai bánh 21,5–22 cm)
  double metersPerStep() const;
};

struct EkfCfg {
  double sigma_d_per_m = 0.02;     // độ lệch chuẩn quãng đường, căn bậc hai theo mét (σ² = k²·|d|)
  double sigma_lat_per_m = 0.01;   // trượt ngang
  double sigma_gyro = 0.01;        // rad/s/√Hz
  double sigma_bias_rw = 0.0001;   // rad/s/√s (độ trôi bias MPU-6050 rất chậm)
  double init_sigma_bias = 0.02;   // rad/s
  double sat_noise_mult = 5.0;     // firmware báo chạm giới hạn -> nhiễu quãng đường ×
  double zupt_window = 1.0;        // s
  double zupt_disp = 0.005;        // m, dịch chuyển ròng mỗi bánh
  double zupt_gyro = 0.03;         // rad/s (firmware đã trừ offset gyro lúc khởi động -> bias còn lại nhỏ)
  double zupt_pitch_rate = 0.5;    // rad/s
  double zupt_sigma = 0.003;       // rad/s
  bool use_wheel_omega = false;   // cần wheel_base đo chính xác + hai bánh cùng tỉ lệ, không thì làm lệch bias
  double wheel_omega_window = 0.1; // s
  double wheel_omega_sigma = 0.15; // rad/s
  double pitch_filter_tau = 0.5;   // s, bộ lọc bù khi firmware cũ không gửi pitch
};

struct CameraCfg {
  int width = 640, height = 480;   // độ phân giải lúc hiệu chỉnh
  double fx = 635, fy = 635, cx = 320, cy = 240;
  std::vector<double> dist{0, 0, 0, 0, 0};  // k1 k2 p1 p2 k3
  double yaw_deg = 90;             // φ: trục x ảnh so với trục x xe (90 = mép trên ảnh hướng mũi xe)
  double mount_roll_deg = 0, mount_pitch_deg = 0;
  double offset_x = 0, offset_y = 0;   // vị trí camera so với tâm trục bánh (m, khung xe)
  double height_above_axle = 0.15;     // m, để bù dịch chuyển camera khi thân chúi
  double ceiling_height = 2.30;        // m từ camera tới trần; 0 = tự ước lượng
  double max_pitch_deg = 8;
  double max_pitch_rate = 1.5;     // rad/s
  double max_yaw_rate = 1.5;       // rad/s
};

struct FrontendCfg {
  int orb_features = 500;
  int orb_fast_threshold = 12;
  int min_features = 100;
  double kf_min_dist = 0.30;
  double kf_min_angle_deg = 15;
  double blind_kf_dist = 0.60;
  double path_sample = 0.02;
  double debug_jpg_period = 0.5;   // s, ghi ảnh đặc trưng cho web (0 = tắt)
};

struct LoopCfg {
  double search_radius = 1.0;
  int min_kf_gap = 20;
  int neighbor_edges = 3;
  int max_candidates = 3;
  double ratio_test = 0.7;
  double ransac_px = 3.0;
  int min_inliers = 30;
  double scale_min = 0.95, scale_max = 1.05;
  double max_pred_dist = 0.5;
  double max_pred_angle_deg = 20;
  double neighbor_max_dist = 1.0;      // m: cạnh lân cận lệch odometry hơn thế = bỏ (rộng: odometry có thể sai nhiều khi kẹt bánh)
  double neighbor_max_angle_deg = 30;
  double sigma_xy = 0.03;
  double sigma_th_deg = 1.5;
  double huber_k = 1.345;
  double reloc_period = 0.5;
  int reloc_confirm = 2;
  double reloc_agree_dist = 0.2;
  double reloc_agree_angle_deg = 10;
  double reloc_timeout = 4.0;      // s, giả thuyết cũ hơn thì bỏ
  double loc_period = 0.5;
  double loc_min_move = 0.10;
};

struct LocalizationCfg {
  double max_map_sigma = 0.30;     // m: vượt thì CẢNH BÁO
  bool sigma_block = false;        // true: vượt max_map_sigma thì bỏ định vị / không cho goto (cách cũ)
  double drift_per_m = 0.05;       // m σ/√m quãng đường
  double drift_th_per_m_deg = 2.0;
  double chi2_gate = 11.34;        // 3 bậc tự do, 99%
};

struct GridCfg {
  double resolution = 0.05;
  double center_tolerance = 0.05;
  double margin = 0.8;
};

struct PlannerCfg {
  double edge_weight = 2.0;
  double waypoint_spacing = 0.10;
  double max_snap = 1.0;
  // > 0: ô chỉ thuộc footprint (thân xe đã quét qua, ngoài center_layer) cũng đi được, chi phí ×(1 + footprint_cost).
  // Nối các đoạn quỹ đạo song song / lần lập bản đồ khác nhau mà trên ảnh nhìn liền nhau. 0 = tắt.
  double footprint_cost = 4.0;
  // Dải thăm dò: ô CHƯA đi cách vùng đã đi ≤ explore_band (m) cũng đi được, chi phí ×(1 + explore_cost). Chi phí cao
  // -> A* ưu tiên chắc vùng đã đi, chỉ lấn ra ngoài khi đường đã biết dài hơn nhiều (vd vật cản chắn đường cũ).
  // Không dựa vào siêu âm "thấy trống". explore_band = 0: tắt.
  double explore_band = 0.40;
  double explore_cost = 6.0;
};

struct ControllerCfg {
  double rate_hz = 20;
  double v_max = 0.15, v_min = 0.03;
  double w_max = 1.0, w_min_rotate = 0.25;
  double acc_v = 0.3, acc_w = 2.0;
  double lookahead = 0.30;
  double goal_tol_xy = 0.10;
  double goal_tol_theta_deg = 10;
  double rotate_in_place_deg = 50;
  double rotate_exit_deg = 15;
  double k_rot = 1.5;
  double k_v_goal = 0.8;
  double stuck_time = 8.0;
  double progress_min = 0.05;
  // Kẹt -> vật cản siêu âm không thấy: đang bám đường, sau mỗi bump_window giây nếu lệnh tiến cộng dồn ≥ bump_min_cmd
  // mà xe (pose map) chỉ dời < bump_ratio × chừng đó -> "blocked" + báo vật cản ảo trước mũi xe. bump_window = 0: tắt
  double bump_window = 3.0;
  double bump_min_cmd = 0.12;
  double bump_ratio = 0.3;
  double mcu_timeout = 0.2;
  double max_pitch_deg = 20;
  double max_pitch_rate = 3.0;
  // Vật cản (siêu âm): giảm tốc theo khoảng trống phía trước, bị chặn -> quét, chờ, chạy lại A*
  double stop_dist = 0.20;         // m khoảng trống: v = 0 khi tiến (dừng DỨT KHOÁT, không bò dần tới 0)
  double slow_dist = 0.55;         // m: bắt đầu giảm tốc
  double reblock_window_s = 15;    // s: vừa thoát "blocked" mà bị chặn lại trong chừng này -> không chờ, quét lại ngay
  double stop_release = 0.06;      // m: đã dừng vì vật thì chỉ đi lại khi khoảng trống > stop_dist + đây (không lắc
                                   // dừng / chạy sát vật)
  double slow_min_frac = 0.35;     // trong vùng chậm tốc độ giảm tuyến tính xuống còn v_max × đây, tới stop_dist thì 0
  double hold_block_s = 0.3;       // siêu âm giữ xe đứng lâu hơn -> coi như bị chặn
  // Bị chặn: quét ±scan_deg, tìm đường; không có thì quét rộng thêm scan_step_deg (25 -> 50 -> 75 -> 100) và tìm
  // lại; mỗi lần quét siêu âm thấy thêm chỗ trống / vật cản hai bên để A* có đường vòng
  double scan_deg = 25;
  double scan_step_deg = 25;
  double scan_max_deg = 100;
  double scan_w_frac = 0.8;        // tốc độ quay khi quét = w_max × đây
  double block_wait_s = 3.0;       // chờ vật tạm tự đi trước khi tìm đường khác (chỉ lần quét đầu)
  double replan_retry_s = 2.0;
  double max_block_s = 60.0;       // không có đường lâu hơn -> huỷ
  double look_pause_s = 0.3;       // dừng sau khi xoay tại chỗ để siêu âm đo hướng mới
};

// Xử lý siêu âm (vị trí cảm biến DO ESP32 GỬI, không cấu hình ở đây)
struct SonarCfg {
  bool enable = true;
  double max_pitch_deg = 8;        // thân chúi hơn -> chùm có thể quét sàn: bỏ số đo
  double gate_move = 0.03;         // m: chỉ cập nhật lưới khi cảm biến đã dời...
  double gate_turn_deg = 3;        // ... hoặc xoay từ lần cập nhật trước (số đo đứng yên không độc lập)
  double gate_time = 0.3;          // s: xe đứng yên vẫn nhận số đo TRÚNG gần (≤ gate_hit_range) mỗi chừng này giây,
  double gate_hit_range = 0.8;     // để vật vừa chắn trước mặt xe được xác nhận nhanh (0 = tắt)
  double fresh_s = 0.5;            // số đo cũ hơn không dùng cho khoảng trống phía trước
  double corridor = 0.13;          // m nửa bề rộng hành lang thân xe (thân 0,11 + 2 cm)
  // HC-SR04 hay mất vang khi vật rất gần / xiên / mềm: "không vang" ngay sau số đo gần (≤ near_hold_range, trong
  // near_hold_s) coi như vật vẫn ở đó (khoảng trống, lập lại đường) và KHÔNG ghi "trống" vào lưới (không xoá vật vừa thấy)
  double near_hold_s = 0.5;
  double near_hold_range = 0.7;
};

// Bản đồ vật cản log-odds (kiểu EGO-Planner)
struct ObstacleCfg {
  double resolution = 0.05;
  double p_hit = 0.65, p_miss = 0.35, p_min = 0.12, p_max = 0.90, p_occ = 0.80;
  double edge_weight = 0.5;        // trọng số "trúng" ở mép chùm (1 ở trục)
  int rays = 7;
  double hit_range = 1.2;          // m: chỉ ghi "trúng" khi d ≤ đây (xa hơn cung quá rộng, chỉ dùng để xoá trống)
  double no_echo_free = 1.2;       // m: "không có vang" chỉ xoá trống tới đây
  double temp_tau = 25.0;          // s: lớp tạm quên dần
  double temp_window = 3.0;        // m nửa cạnh cửa sổ lớp tạm quanh xe
  bool static_layer = false;       // ghi / dùng lớp tĩnh (siêu âm vào bản đồ). Tắt: siêu âm chỉ để tránh vật lúc chạy
  double inflate = 0.13;           // m phình ô vật cản cho A* (thân 0,11 + 2 cm)
  double block_radius = 0.10;      // m: đường đang đi coi là "bị chặn" khi qua gần ô vật cản hơn chừng này (nhỏ hơn
                                   // inflate để đường A* vừa lập không tự báo bị chặn vì sai số rời rạc)
  double check_ahead = 1.0;        // m đường phía trước để kiểm tra bị chặn
  double replan_sonar_range = 0.8; // m: lập lại đường thì cộng thêm cung số đo siêu âm hiện tại ≤ chừng này làm vật cản
  double replan_start_snap = 0.30; // m: điểm đầu khi lập lại đường được dời tối đa
  double replan_memory_s = 10.0;   // s: lập lại đường dùng mọi số đo trúng ≤ replan_sonar_range trong chừng này (cả lúc
                                   // quét), không chỉ số đo hiện tại -> đường mới không cắt qua vật vừa thấy khi quét
  double soft_margin = 0.10;       // m: ô cách vật cản < inflate + đây đi được nhưng đắt như footprint (A* giữ khoảng cách)
  double early_replan_dist = 0.45; // m: vật cản trên đường còn xa hơn chừng này -> lập đường vòng ngay khi đang chạy
                                   // (không dừng / quét / chờ); không có đường mới dừng như cũ. 0 = tắt
  double early_replan_period = 1.0;// s giữa hai lần thử lập sớm
  // Vật cản "va chạm" (controller báo kẹt: lệnh tiến mà xe không đi): đặt vật cản ảo trước mũi xe
  double bump_ahead = 0.05;        // m tính từ mép thân (body_radius + đây)
  double bump_halfwidth = 0.08;    // m nửa bề ngang (3 điểm: giữa và hai bên)
  double bump_ttl = 180.0;         // s rồi tự quên (xoá sớm bằng công cụ Xoá vật cản / Xoá vật cản tạm)
};

struct QualityCfg {
  int min_keyframes = 10;
  double min_visual_ratio = 0.6;
  double min_neighbor_ratio = 0.5;
  int min_loops = 1;
};

struct Config {
  RobotCfg robot;
  EkfCfg ekf;
  CameraCfg camera;
  FrontendCfg frontend;
  LoopCfg loop;
  LocalizationCfg loc;
  GridCfg grid;
  PlannerCfg planner;
  ControllerCfg controller;
  SonarCfg sonar;
  ObstacleCfg obstacles;
  QualityCfg quality;
  std::vector<std::string> warnings;  // giá trị TBD đang dùng mặc định
  std::string source_text;            // nội dung file (lưu vào config_snapshot.yaml)

  static Config load(const std::string &path);   // ném std::runtime_error nếu lỗi cú pháp
  static Config defaults();
};

}  // namespace slam

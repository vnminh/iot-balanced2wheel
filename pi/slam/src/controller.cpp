#include "slam/controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace slam {

void Controller::start(const std::vector<Eigen::Vector2d> &wps, std::optional<double> goal_th, double t,
                       const std::vector<size_t> &stops, bool replan) {
  if (replan && state_ == "blocked") {
    reblock_until_ = t + cfg_.reblock_window_s;
    prev_amp_ = scan_amp_;
  } else if (!replan) {
    reblock_until_ = -1e18;
  }
  wps_ = wps;
  stops_.clear();
  for (size_t k : stops)
    if (k + 1 < wps.size() && (stops_.empty() || k > stops_.back())) stops_.push_back(k);
  goal_th_ = goal_th;
  idx_ = 0;
  v_ = w_ = 0;
  state_ = wps_.empty() ? "arrived" : "following";
  reason_.clear();
  t0_ = t;
  best_ = 1e18;
  best_t_ = t;
  replan_req_ = false;
  hold_t_ = look_until_ = -1;
  scan_phase_ = 0;
  sonar_latch_ = false;
  blk_cause_.clear();
  bump_t0_ = -1;
  bump_ = false;
}

void Controller::enterBlocked(const ControlInput &in, const std::string &cause) {
  state_ = "blocked";
  blk_cause_ = cause;
  blk_t0_ = in.t;
  replan_req_ = false;
  scan_phase_ = 0;
  if (in.t < reblock_until_) {   // vừa thoát blocked đã bị chặn lại: vật đứng yên, không chờ; giữ biên độ quét
    scan_amp_ = std::max(cfg_.scan_deg, prev_amp_);
    replan_due_ = in.t;
  } else {
    scan_amp_ = cfg_.scan_deg;
    replan_due_ = in.t + cfg_.block_wait_s;
  }
  rescan_ = false;
  scan_ref_ = in.odom.th;
  hold_t_ = -1;
  v_ = 0;   // xe chậm: dừng ngay (firmware còn làm mượt 0,4 m/s²)
  w_ = 0;
}

void Controller::replanFailed(double retry_at) {
  replan_req_ = false;
  if (state_ == "blocked" && scan_amp_ + 1e-6 < cfg_.scan_max_deg && cfg_.scan_step_deg > 0) {
    // chưa có đường: quét rộng hơn (siêu âm thấy thêm chỗ trống / vật hai bên) rồi tìm lại ngay sau khi quét xong
    scan_amp_ = std::min(cfg_.scan_max_deg, scan_amp_ + cfg_.scan_step_deg);
    scan_phase_ = 0;
    rescan_ = true;
    replan_due_ = -1e18;
  } else {
    rescan_ = false;
    replan_due_ = retry_at;
  }
}

void Controller::cancel(const std::string &reason) {
  if (active()) {
    state_ = "aborted";
    reason_ = reason;
  }
  v_ = w_ = 0;
}

void Controller::clear() {
  state_ = "idle";
  reason_.clear();
  wps_.clear();
  goal_th_.reset();
  v_ = w_ = 0;
}

ControlOutput Controller::tick(const ControlInput &in, double dt) {
  ControlOutput out;
  if (!active()) return out;
  const ControllerCfg &c = cfg_;

  // --- An toàn (bắt buộc) ---
  std::string why;
  char buf[160];
  if (!in.balancing)
    why = "Xe không còn cân bằng";
  else if (in.mcu_age > c.mcu_timeout)
    std::snprintf(buf, sizeof buf, "Mất dữ liệu từ ESP32 (%.2f s)", in.mcu_age), why = buf;
  else if (!in.localized)
    why = "Mất định vị trên bản đồ";
  else if (std::fabs(in.pitch) > deg2rad(c.max_pitch_deg))
    std::snprintf(buf, sizeof buf, "Góc nghiêng bất thường %.0f° (va chạm?)", rad2deg(in.pitch)), why = buf;
  else if (std::fabs(in.pitch_rate) > c.max_pitch_rate)
    std::snprintf(buf, sizeof buf, "Thân xe giật mạnh %.1f rad/s (va chạm?)", in.pitch_rate), why = buf;
  if (!why.empty()) {
    cancel(why);
    return out;
  }

  // --- Waypoint sang frame odom ---
  const Pose2 T_odom_map = in.T_map_odom.inverse();
  auto wp = [&](size_t k) { return T_odom_map * wps_[k]; };
  const Eigen::Vector2d p = in.odom.t();
  const double th = in.odom.th;

  // Tiến độ: chỉ tiến lần lượt (không nhảy cóc) khi đã tới gần waypoint hoặc đã vượt qua nó theo hướng đoạn
  // kế tiếp. Đường mission có thể quay đầu / đi lại đoạn cũ: waypoint "gần nhất" có thể nằm ở chặng sau.
  while (idx_ + 1 < wps_.size()) {
    const Eigen::Vector2d a = wp(idx_), b = wp(idx_ + 1);
    if (!stops_.empty() && idx_ == stops_.front()) {   // điểm nhiệm vụ: phải chạm mới đi tiếp
      if ((a - p).norm() >= c.goal_tol_xy) break;
      stops_.erase(stops_.begin());
      ++idx_;
    } else if ((a - p).norm() < 0.5 * c.lookahead || (p - a).dot(b - a) > 0) {
      ++idx_;
    } else {
      break;
    }
  }
  // --- Bị chặn: quét, chờ, xin lập lại đường ---
  if (state_ == "blocked") {
    remaining_ = (wp(std::min(idx_, wps_.size() - 1)) - p).norm();
    if (in.t - blk_t0_ > c.max_block_s) {
      std::snprintf(buf, sizeof buf, "Đường bị vật cản chặn quá %.0f s", c.max_block_s);
      cancel(buf);
      return out;
    }
    double w = 0;
    if (scan_phase_ < 3) {   // 0: quay +scan_amp_, 1: quay −scan_amp_, 2: về hướng cũ
      // ±100° vượt ±180° không sao: wrapAngle(tgt − th) vẫn chọn chiều ngắn, biên độ < 180° nên không quay vòng sai
      const double tgt = scan_ref_ + (scan_phase_ == 0 ? 1 : scan_phase_ == 1 ? -1 : 0) * deg2rad(scan_amp_);
      double e = wrapAngle(tgt - th);
      // từ +A sang −A (2A có thể > 180°): đi qua hướng cũ, không đi đường tắt phía sau
      if (scan_phase_ == 1 && 2 * scan_amp_ > 180 && e > M_PI / 2) e -= 2 * M_PI;
      herr_ = e;
      if (std::fabs(e) < deg2rad(4)) {
        ++scan_phase_;
      } else {
        const double ws = std::clamp(c.scan_w_frac, 0.2, 1.0) * c.w_max;
        w = std::clamp(c.k_rot * e, -ws, ws);
        if (std::fabs(w) < c.w_min_rotate) w = std::copysign(c.w_min_rotate, e);
      }
    } else if (!in.path_blocked && in.clear_front > c.stop_dist + c.stop_release) {
      state_ = "following";   // vật đã đi / không chặn thật: đi tiếp đường cũ
      reblock_until_ = in.t + c.reblock_window_s;
      prev_amp_ = scan_amp_;
      best_ = 1e18;
      best_t_ = in.t;
      look_until_ = in.t + c.look_pause_s;
      out.active = true;
      return out;
    } else if (in.t >= replan_due_ && !replan_req_) {
      replan_req_ = true;     // SlamSystem chạy lại A*
    }
    const double dw = c.acc_w * dt;
    w_ += std::clamp(w - w_, -dw, dw);
    v_ = 0;
    out.w = w_;
    out.active = true;
    return out;
  }

  const Eigen::Vector2d goal = wp(wps_.size() - 1);
  const double goal_dist = (goal - p).norm();
  remaining_ = (wp(idx_) - p).norm();
  for (size_t k = idx_ + 1; k < wps_.size(); k++) remaining_ += (wps_[k] - wps_[k - 1]).norm();

  double v = 0, w = 0;
  double sonar_cap = 1e9;   // trần tốc độ do siêu âm: giảm tức thì, không qua giới hạn gia tốc
  const bool at_goal = goal_dist < c.goal_tol_xy && idx_ + 2 >= wps_.size();   // tới đích CUỐI (không phải đi ngang qua)
  if (state_ == "final_rotate" || at_goal) {
    if (!goal_th_) {
      state_ = "arrived";
      v_ = w_ = 0;
      return out;
    }
    state_ = "final_rotate";
    const double e = wrapAngle((T_odom_map.th + *goal_th_) - th);
    herr_ = e;
    if (std::fabs(e) < deg2rad(c.goal_tol_theta_deg)) {
      state_ = "arrived";
      v_ = w_ = 0;
      return out;
    }
    w = std::clamp(c.k_rot * e, -c.w_max, c.w_max);
    if (std::fabs(w) < c.w_min_rotate) w = std::copysign(c.w_min_rotate, e);
  } else {
    // Điểm lookahead: đi dọc đường từ waypoint hiện tại một quãng = lookahead (theo chiều dài đường, không theo
    // khoảng cách thẳng, để không cắt tắt qua chỗ quay đầu)
    Eigen::Vector2d la = goal;
    // không nhìn quá điểm nhiệm vụ chưa chạm (không cắt góc qua nó)
    const size_t lim = stops_.empty() ? wps_.size() - 1 : stops_.front();
    double acc = (wp(idx_) - p).norm();
    if (acc >= c.lookahead || idx_ >= lim) {
      la = wp(idx_);
    } else {
      la = wp(lim);
      for (size_t k = idx_ + 1; k <= lim; k++) {
        acc += (wps_[k] - wps_[k - 1]).norm();
        if (acc >= c.lookahead) {
          la = wp(k);
          break;
        }
      }
    }
    const Eigen::Vector2d d = la - p;
    const double e = wrapAngle(std::atan2(d.y(), d.x()) - th);
    herr_ = e;
    if (state_ == "following" && std::fabs(e) > deg2rad(c.rotate_in_place_deg)) state_ = "rotating";
    if (state_ == "rotating" && std::fabs(e) < deg2rad(c.rotate_exit_deg)) {
      state_ = "following";
      look_until_ = in.t + c.look_pause_s;   // siêu âm chỉ nhìn phía trước: đo hướng mới rồi mới tiến
    }
    if (state_ == "rotating") {
      w = std::clamp(c.k_rot * e, -c.w_max, c.w_max);
      if (std::fabs(w) < c.w_min_rotate) w = std::copysign(c.w_min_rotate, e);
    } else {
      const double Ld = std::max(d.norm(), 1e-3);
      v = std::clamp(c.k_v_goal * remaining_, c.v_min, c.v_max);   // chỉ chậm lại ở đích cuối
      // Siêu âm: giảm tốc theo khoảng trống phía trước
      if (in.clear_front <= c.stop_dist) sonar_latch_ = true;
      else if (in.clear_front > c.stop_dist + c.stop_release) sonar_latch_ = false;
      if (in.clear_front < c.slow_dist || sonar_latch_) {
        // Vùng chậm: giảm tuyến tính xuống v_max·slow_min_frac; qua stop_dist thì 0 ngay (dừng dứt khoát)
        const double u = std::clamp((in.clear_front - c.stop_dist) / std::max(1e-3, c.slow_dist - c.stop_dist), 0.0, 1.0);
        const double cap = sonar_latch_ ? 0.0 : c.v_max * (c.slow_min_frac + (1 - c.slow_min_frac) * u);
        v = std::min(v, cap);
        sonar_cap = cap;
      }
      if (in.t < look_until_) v = 0;
      const double kappa = 2.0 * std::sin(e) / Ld;
      w = kappa * v;
      if (std::fabs(w) > c.w_max) {
        w = std::copysign(c.w_max, w);
        v = std::fabs(w / kappa);
      }
      if (v <= 1e-4) w = (in.t < look_until_) ? 0 : w;   // đang dừng vì siêu âm: không quay theo cung
      // Siêu âm chặn (v = 0) mà đường đi lệch hướng: xoay tại chỗ về phía đường (vd đường vòng vừa lập) thay vì
      // đứng yên chờ bị coi là "chặn" lần nữa
      if (sonar_cap <= 0 && in.t >= look_until_ && std::fabs(e) > deg2rad(c.rotate_exit_deg)) {
        v = 0;
        w = std::clamp(c.k_rot * e, -c.w_max, c.w_max);
        if (std::fabs(w) < c.w_min_rotate) w = std::copysign(c.w_min_rotate, e);
      }
    }
  }

  // --- Phát hiện bị chặn (chỉ khi đang bám đường, chưa tới đích) ---
  if (state_ == "following" || state_ == "rotating") {
    if (in.path_blocked) {
      enterBlocked(in, "Vật cản trên đường phía trước");
      out.active = true;   // vẫn đang goto (đứng yên), không phải kết thúc
      return out;
    }
    if (state_ == "following" && (sonar_latch_ || in.clear_front < c.stop_dist + 0.02) && in.t >= look_until_ &&
        std::fabs(herr_) <= deg2rad(c.rotate_exit_deg)) {
      if (hold_t_ < 0) hold_t_ = in.t;
      if (in.t - hold_t_ > c.hold_block_s) {
        enterBlocked(in, "Siêu âm: vật sát phía trước");
        out.active = true;
        return out;
      }
    } else {
      hold_t_ = -1;
    }
  }

  // Tiến triển: còn lại + lệch hướng quy ra mét. Lâu không giảm -> vướng / bánh kẹt
  const double prog = remaining_ + 0.15 * std::fabs(herr_);
  if (prog < best_ - c.progress_min) {
    best_ = prog;
    best_t_ = in.t;
  } else if (in.t - best_t_ > c.stuck_time) {
    std::snprintf(buf, sizeof buf, "Không tiến gần hơn trong %.0f s (vướng vật / bánh kẹt?)", c.stuck_time);
    cancel(buf);
    return out;
  }

  // Giới hạn gia tốc (xe cân bằng)
  const double dv = c.acc_v * dt, dw = c.acc_w * dt;
  v_ += std::clamp(v - v_, -dv, dv);
  w_ += std::clamp(w - w_, -dw, dw);
  if (v_ > sonar_cap) v_ = sonar_cap;   // vật cản phía trước: hạ tốc độ ngay (firmware tự hãm bằng vòng cân bằng)

  // Kẹt: lệnh tiến cộng dồn đủ lớn mà xe (pose map, có hiệu chỉnh ảnh) gần như không dời -> vật cản siêu âm không
  // thấy (thấp / mỏng / mềm / xiên) hoặc bánh vướng: dừng như bị chặn, SlamSystem đặt vật cản ảo rồi tìm đường khác
  if (c.bump_window > 0 && state_ == "following") {
    const Pose2 pm = in.T_map_odom * in.odom;
    if (bump_t0_ < 0) bump_t0_ = in.t, bump_p0_ = pm.t(), bump_cmd_ = 0;
    bump_cmd_ += std::max(0.0, v_) * dt;
    if (in.t - bump_t0_ >= c.bump_window) {
      const double moved = (pm.t() - bump_p0_).norm();
      if (bump_cmd_ >= c.bump_min_cmd && moved < c.bump_ratio * bump_cmd_) {
        std::snprintf(buf, sizeof buf, "Kẹt: lệnh tiến %.0f cm mà xe chỉ đi %.0f cm (vật siêu âm không thấy?)",
                      bump_cmd_ * 100, moved * 100);
        bump_ = true;
        bump_pose_ = pm;
        enterBlocked(in, buf);
        out.active = true;
        return out;
      }
      bump_t0_ = in.t, bump_p0_ = pm.t(), bump_cmd_ = 0;
    }
  } else {
    bump_t0_ = -1;
  }
  out.v = v_;
  out.w = w_;
  out.active = true;
  return out;
}

}  // namespace slam

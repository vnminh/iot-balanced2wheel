// Siêu âm + bản đồ vật cản log-odds + controller bị chặn.
#include <gtest/gtest.h>

#include <cmath>

#include "slam/controller.h"
#include "slam/obstacle_grid.h"
#include "slam/planner.h"
#include "slam/sonar.h"

using namespace slam;

namespace {
LogOddsParams params() {
  ObstacleCfg c;
  return LogOddsParams::from(c);
}

// Khoảng cách tới điểm gần nhất của đĩa (tâm c, bán kính r) trong chùm ±half
double rangeTo(const Pose2 &s, double half, const Eigen::Vector2d &c, double r) {
  double best = -1;
  for (int k = 0; k < 31; k++) {
    const double a = s.th - half + 2 * half * k / 30;
    const Eigen::Vector2d d(std::cos(a), std::sin(a)), o = s.t();
    const double b = d.dot(o - c), cc = (o - c).squaredNorm() - r * r, disc = b * b - cc;
    if (disc < 0) continue;
    const double t = -b - std::sqrt(disc);
    if (t > 0 && (best < 0 || t < best)) best = t;
  }
  return best;
}
}  // namespace

TEST(Sonar, GeometryParseAndClearance) {
  // 3 cảm biến như firmware mặc định
  const uint8_t raw[] = {1, 3, 0xD0, 0x07,
                         80, 0, 50, 0, 0xA0, 0x0F, 15, 120, 0,                // (80, 50) mm, +40°
                         90, 0, 0, 0, 0, 0, 15, 150, 0,                       // (90, 0), 0°
                         80, 0, 0xCE, 0xFF, 0x60, 0xF0, 15, 120, 0};          // (80, −50), −40°
  SonarGeometry g;
  ASSERT_TRUE(SonarGeometry::parse(raw, sizeof raw, g));
  ASSERT_EQ(g.sensors.size(), 3u);
  EXPECT_NEAR(g.max_range, 2.0, 1e-9);
  EXPECT_NEAR(g.sensors[0].mount.th, deg2rad(40), 1e-6);
  EXPECT_NEAR(g.sensors[2].mount.y, -0.05, 1e-9);
  EXPECT_NEAR(g.sensors[1].half, deg2rad(15), 1e-9);
  // Chỉ cảm biến giữa thấy vật 40 cm: khoảng trống ≈ 0,40·cos15°
  EXPECT_NEAR(frontClearance(g, {-1, 0.40, -1}, 0.15), 0.40 * std::cos(deg2rad(15)), 0.01);
  // Cảm biến bên thấy vật xa (1 m ở 25..55°): nằm ngoài hành lang thân xe -> không chặn
  EXPECT_TRUE(std::isinf(frontClearance(g, {1.0, -1, -1}, 0.15)));
  // Cảm biến bên thấy vật sát (15 cm): có điểm trong hành lang
  EXPECT_LT(frontClearance(g, {0.15, -1, -1}, 0.15), 0.15);
  EXPECT_FALSE(SonarGeometry::parse(raw, 10, g));   // thiếu byte
  // Bố trí 3 trước không có cảm biến sau: khoảng trống khi lùi = không biết (inf)
  EXPECT_TRUE(std::isinf(frontClearance(g, {0.2, 0.2, 0.2}, 0.15, -1)));
}

TEST(Sonar, RearClearanceFiveSensors) {
  // 5 cảm biến trên khung tròn R = 70 mm: 3 trước (0°, ±36°), 2 sau (±162°)
  SonarGeometry g;
  auto add = [&](double x, double y, double yaw) {
    SonarSensor s;
    s.mount = Pose2(x, y, deg2rad(yaw));
    s.half = deg2rad(15);
    g.sensors.push_back(s);
  };
  add(0.057, 0.041, 36); add(0.070, 0, 0); add(0.057, -0.041, -36); add(-0.067, 0.021, 162); add(-0.067, -0.021, -162);
  // Vật sau lưng 30 cm (hai cảm biến sau cùng thấy): lùi bị giới hạn, tiến thì không
  const std::vector<double> d{-1, -1, -1, 0.30, 0.30};
  const double rear = frontClearance(g, d, 0.15, -1);
  EXPECT_GT(rear, 0.25);
  EXPECT_LT(rear, 0.31);
  EXPECT_TRUE(std::isinf(frontClearance(g, d, 0.15, +1)));
  // Vật trước mặt 40 cm: chỉ ảnh hưởng chiều tiến
  const std::vector<double> f{-1, 0.40, -1, -1, -1};
  EXPECT_NEAR(frontClearance(g, f, 0.15, +1), 0.40 * std::cos(deg2rad(15)), 0.01);
  EXPECT_TRUE(std::isinf(frontClearance(g, f, 0.15, -1)));
}

TEST(Obstacle, ConvergesOnTrueObjectFromSeveralPoses) {
  const LogOddsParams p = params();
  LogOddsGrid g(0.05, 0);
  const Eigen::Vector2d obj(1.5, 0.0);
  const double half = deg2rad(15);
  // Xe tiến lại gần và lệch dần (mỗi vị trí đã qua cổng dời / xoay)
  for (int k = 0; k < 12; k++) {
    const Pose2 s(0.1 * k, -0.4 + 0.07 * k, std::atan2(obj.y() - (-0.4 + 0.07 * k), obj.x() - 0.1 * k) + deg2rad(5 * ((k % 3) - 1)));
    g.integrate(s, half, rangeTo(s, half, obj, 0.05), 2.0, 0, p);
  }
  const auto occ = g.occupied(0, p.locc);
  ASSERT_FALSE(occ.empty());
  int near = 0;
  for (const auto &c : occ) near += (c - obj).norm() < 0.12;
  EXPECT_GE(near, 1);
  EXPECT_LE(int(occ.size()) - near, 2);   // gần như không có ô sai
}

TEST(Obstacle, SingleReadingIsOnlyCandidate) {
  const LogOddsParams p = params();
  LogOddsGrid g(0.05, 0);
  g.integrate(Pose2(0, 0, 0), deg2rad(15), 1.0, 2.0, 0, p);
  EXPECT_TRUE(g.occupied(0, p.locc).empty());   // một lần đo: cả cung chỉ là ứng viên
  EXPECT_GT(g.value(20, 0, 0), 0);              // ô trên cung ở trục: có bằng chứng
  EXPECT_LT(g.value(10, 0, 0), 0);              // ô bên trong nón: trống
}

TEST(Obstacle, TemporaryLayerForgets) {
  const LogOddsParams p = params();
  LogOddsGrid g(0.05, 25.0);
  for (int k = 0; k < 8; k++) g.integrate(Pose2(0, 0.01 * k, 0), deg2rad(15), 1.0, 2.0, 0, p);
  EXPECT_FALSE(g.occupied(0, p.locc).empty());
  EXPECT_TRUE(g.occupied(60, p.locc).empty());   // 60 s sau (τ 25 s): đã quên
}

TEST(Obstacle, NoEchoClearsOnlyNearby) {
  const LogOddsParams p = params();
  LogOddsGrid g(0.05, 0);
  g.integrate(Pose2(0, 0, 0), deg2rad(15), 0.0, 2.0, 0, p);   // không có vang
  EXPECT_LT(g.value(10, 0, 0), 0);    // 0,5 m: trống
  EXPECT_EQ(g.value(30, 0, 0), 0);    // 1,5 m: không biết (sóng có thể dội lệch)
}

TEST(Obstacle, MaskAndPathBlocked) {
  TraversedGrid tg;
  tg.build({{{0, 0}, {3, 0}}}, 0.05, 0.10, 0.05, 0.5);
  const std::vector<Eigen::Vector2d> obst{{1.5, 0.02}};
  const cv::Mat m = obstacleMask(tg, obst, 0.15);
  int i, j;
  ASSERT_TRUE(tg.toCell({1.5, 0.0}, i, j));
  EXPECT_EQ(m.at<uchar>(j, i), 255);
  ASSERT_TRUE(tg.toCell({1.3, 0.0}, i, j));
  EXPECT_EQ(m.at<uchar>(j, i), 0);
  EXPECT_NEAR(pathBlockedAt({{0, 0}, {1, 0}, {2, 0}}, obst, 0.15), 1.5, 0.03);   // vị trí chiếu của vật lên đường
  EXPECT_LT(pathBlockedAt({{0, 0}, {1, 0}}, obst, 0.15), 0);           // ngoài 1 m phía trước
  EXPECT_LT(pathBlockedAt({{2, 0}, {3, 0}}, obst, 0.15), 0);           // vật ở sau lưng
  EXPECT_LT(pathBlockedAt({{1, 0}, {1.4, 0}}, {{1.5, 0}}, 0.15, true), 0);   // vật sau đích cuối
}

TEST(Obstacle, AStarAvoidsMaskedCells) {
  // Vòng chữ nhật 3 × 2 m: chắn cạnh dưới thì A* phải đi vòng 3 cạnh kia
  TraversedGrid tg;
  tg.build({{{0, 0}, {3, 0}, {3, 2}, {0, 2}, {0, 0}}}, 0.05, 0.10, 0.05, 0.5);
  PlannerCfg pc;
  PlanResult direct = planPath(tg, {0, 0}, {3, 0}, pc, 0.05);
  ASSERT_TRUE(direct.ok);
  EXPECT_LT(direct.length, 3.3);
  TraversedGrid blocked = tg;
  blocked.center = tg.center.clone();
  const cv::Mat m = obstacleMask(tg, {{1.5, 0.0}}, 0.15);   // như planRoute: chặn cả center lẫn footprint
  blocked.center.setTo(0, m);
  blocked.footprint = tg.footprint.clone();
  blocked.footprint.setTo(0, m);
  PlanResult around = planPath(blocked, {0, 0}, {3, 0}, pc, 0.05, 0.3);
  ASSERT_TRUE(around.ok);
  EXPECT_GT(around.length, 6.5);
  for (const auto &q : around.path) EXPECT_GT((q - Eigen::Vector2d(1.5, 0)).norm(), 0.15);
}

TEST(Obstacle, StaticLayerFollowsKeyframe) {
  const LogOddsParams p = params();
  StaticObstacles st(0.05);
  Keyframe kf;
  kf.id = 0;
  kf.T_odom = Pose2(0, 0, 0);
  kf.T_map = Pose2(0, 0, 0);
  const Eigen::Vector2d obj(1.0, 0.0);
  for (int k = 0; k < 10; k++) {
    const Pose2 s(0.05 * k, -0.3 + 0.06 * k, std::atan2(obj.y() + 0.3 - 0.06 * k, obj.x() - 0.05 * k));
    SonarObs o;
    o.kf = 0;
    o.rx = float(s.x), o.ry = float(s.y), o.rth = float(s.th);
    o.half = float(deg2rad(15));
    o.d = float(rangeTo(s, deg2rad(15), obj, 0.05));
    st.add(o, kf, p);
  }
  auto centroid = [&](const std::vector<Eigen::Vector2d> &v) -> Eigen::Vector2d {
    Eigen::Vector2d c(0, 0);
    for (const auto &q : v) c += q;
    return c / double(std::max<size_t>(1, v.size()));
  };
  const auto before = st.occupied(p.locc);
  ASSERT_FALSE(before.empty());
  // Tối ưu pose graph dời keyframe 0,3 m sang trái: vật cản dời theo
  std::vector<Keyframe> kfs{kf};
  kfs[0].T_map = Pose2(0, 0.3, 0);
  st.rebuild(kfs, p);
  const auto after = st.occupied(p.locc);
  ASSERT_FALSE(after.empty());
  EXPECT_NEAR((centroid(after) - centroid(before)).y(), 0.3, 0.06);
  // Tẩy
  st.erase(centroid(after), 0.3, p);
  EXPECT_TRUE(st.occupied(p.locc).empty());
}

TEST(ControllerBlocked, ScanWaitReplanResume) {
  ControllerCfg cfg;
  Controller c(cfg);
  std::vector<Eigen::Vector2d> wps;
  for (int k = 1; k <= 20; k++) wps.emplace_back(0.15 * k, 0);
  c.start(wps, std::nullopt, 0);
  Pose2 p;
  double t = 0;
  const double dt = 0.05;
  auto step = [&](bool blocked, double clear) {
    ControlInput in;
    in.t = t;
    in.odom = p;
    in.localized = in.balancing = true;
    in.path_blocked = blocked;
    in.clear_front = clear;
    const ControlOutput o = c.tick(in, dt);
    const double thm = p.th + 0.5 * o.w * dt;
    p = Pose2(p.x + o.v * dt * std::cos(thm), p.y + o.v * dt * std::sin(thm), p.th + o.w * dt);
    t += dt;
    return o;
  };
  for (int k = 0; k < 40; k++) step(false, 1e9);
  EXPECT_EQ(c.state(), "following");
  // Giảm tốc theo khoảng trống (có giới hạn gia tốc nên cần vài chu kỳ)
  ControlOutput o;
  for (int k = 0; k < 10; k++) o = step(false, 0.25);
  EXPECT_LT(o.v, cfg.v_max * 0.5);
  EXPECT_GT(o.v, 0.0);
  // Qua stop_dist: v = 0 NGAY trong một chu kỳ (không qua giới hạn gia tốc)
  o = step(false, cfg.stop_dist - 0.01);
  EXPECT_EQ(o.v, 0.0);
  for (int k = 0; k < 10; k++) step(false, 1e9);   // khoảng trống trở lại
  // Đường bị chặn -> blocked, quét ±25°
  step(true, 0.5);
  EXPECT_EQ(c.state(), "blocked");
  double max_th = -1, min_th = 1;
  bool req = false;
  for (int k = 0; k < 200 && !req; k++) {
    step(true, 0.5);
    max_th = std::max(max_th, p.th), min_th = std::min(min_th, p.th);
    req = c.replanRequested();
  }
  EXPECT_TRUE(req);
  EXPECT_GT(rad2deg(max_th), 20);
  EXPECT_LT(rad2deg(min_th), -20);
  EXPECT_GE(t, 2.0 + cfg.block_wait_s - 0.1);
  c.replanFailed(t + cfg.replan_retry_s);
  EXPECT_FALSE(c.replanRequested());
  // Hết chặn -> đi tiếp (lập đường hụt nên đang quét rộng hơn: quét xong rồi đi)
  for (int k = 0; k < 400 && c.state() != "following"; k++) step(false, 1e9);
  EXPECT_EQ(c.state(), "following");
  // Siêu âm giữ xe đứng > 1 s cũng là bị chặn
  for (int k = 0; k < 40 && c.state() != "blocked"; k++) step(false, 0.10);
  EXPECT_EQ(c.state(), "blocked");
}

namespace {
struct CtlSim {
  ControllerCfg cfg;
  Controller c{cfg};
  Pose2 p;
  double t = 0;
  ControlOutput step(bool blocked, double clear, double dt = 0.05) {
    ControlInput in;
    in.t = t;
    in.odom = p;
    in.localized = in.balancing = true;
    in.path_blocked = blocked;
    in.clear_front = clear;
    const ControlOutput o = c.tick(in, dt);
    const double thm = p.th + 0.5 * o.w * dt;
    p = Pose2(p.x + o.v * dt * std::cos(thm), p.y + o.v * dt * std::sin(thm), p.th + o.w * dt);
    t += dt;
    return o;
  }
  void startLine() {
    std::vector<Eigen::Vector2d> wps;
    for (int k = 1; k <= 30; k++) wps.emplace_back(0.15 * k, 0);
    c.start(wps, std::nullopt, t);
  }
};
}  // namespace

TEST(ControllerBlocked, SonarStopHasReleaseHysteresis) {
  CtlSim s;
  s.startLine();
  for (int k = 0; k < 40; k++) s.step(false, 1e9);
  ControlOutput o = s.step(false, s.cfg.stop_dist - 0.01);
  EXPECT_EQ(o.v, 0.0);
  // Vật vừa lùi ra quá ngưỡng một chút (xe trôi lùi khi giữ vị trí): vẫn đứng, không nhích tới rồi dừng lặp lại
  for (int k = 0; k < 4; k++) o = s.step(false, s.cfg.stop_dist + 0.5 * s.cfg.stop_release);
  EXPECT_EQ(o.v, 0.0);
  // Ra hẳn khỏi vùng nhả: chạy lại
  for (int k = 0; k < 20; k++) o = s.step(false, s.cfg.stop_dist + s.cfg.stop_release + 0.10);
  EXPECT_GT(o.v, 0.0);
}

TEST(ControllerBlocked, ReblockSoonAfterReplanSkipsWait) {
  CtlSim s;
  s.startLine();
  for (int k = 0; k < 20; k++) s.step(false, 1e9);
  s.step(true, 0.5);
  ASSERT_EQ(s.c.state(), "blocked");
  bool req = false;
  const double t1 = s.t;
  for (int k = 0; k < 400 && !req; k++) s.step(true, 0.5), req = s.c.replanRequested();
  ASSERT_TRUE(req);
  const double first = s.t - t1;   // quét + chờ block_wait_s
  // lập lại đường thành công -> đường mới (replan = true)
  std::vector<Eigen::Vector2d> wps;
  for (int k = 1; k <= 30; k++) wps.emplace_back(s.p.x + 0.15 * k * std::cos(s.p.th), s.p.y + 0.15 * k * std::sin(s.p.th));
  s.c.start(wps, std::nullopt, s.t, {}, true);
  for (int k = 0; k < 10; k++) s.step(false, 1e9);
  ASSERT_EQ(s.c.state(), "following");
  // bị chặn lại ngay: không chờ block_wait_s, quét xong là xin lập đường
  s.step(true, 0.5);
  ASSERT_EQ(s.c.state(), "blocked");
  EXPECT_FALSE(s.c.waitingForClear(s.t));
  const double t0 = s.t;
  req = false;
  for (int k = 0; k < 400 && !req; k++) s.step(true, 0.5), req = s.c.replanRequested();
  EXPECT_TRUE(req);
  EXPECT_LE(s.t - t0, std::max(first, 0.1) + 0.1);   // không lâu hơn lần đầu (lần đầu: max(quét, chờ))
  // goto mới của người dùng: quên trí nhớ "vừa bị chặn"
  s.startLine();
  for (int k = 0; k < 5; k++) s.step(false, 1e9);
  s.step(true, 0.5);
  EXPECT_TRUE(s.c.waitingForClear(s.t));
}

// ------------------------------------------------------------------ dải thăm dò + kẹt
namespace {
// Như SlamSystem::planRoute: thêm dải thăm dò rồi chặn ô vật cản (đã phình) ở mọi lớp
TraversedGrid withObstacle(TraversedGrid g, double band, const std::vector<Eigen::Vector2d> &obst) {
  g.addExploreBand(band);
  const cv::Mat m = obstacleMask(g, obst, 0.13);
  g.center = g.center.clone(), g.footprint = g.footprint.clone(), g.explore = g.explore.clone();
  g.center.setTo(0, m), g.footprint.setTo(0, m), g.explore.setTo(0, m);
  return g;
}
}  // namespace

TEST(Explore, StraightCorridorDetoursThroughBand) {
  // Chỉ một đường thẳng đã đi, vật cản chắn giữa: không có lối trong vùng đã đi -> vòng qua dải thăm dò
  TraversedGrid tg;
  tg.build({{{0, 0}, {3, 0}}}, 0.05, 0.11, 0.05, 0.3);
  PlannerCfg pc;
  EXPECT_FALSE(planPath(withObstacle(tg, 0, {{1.5, 0.0}}), {0, 0}, {3, 0}, pc, 0.05, 0.3).ok);
  const PlanResult r = planPath(withObstacle(tg, pc.explore_band, {{1.5, 0.0}}), {0, 0}, {3, 0}, pc, 0.05, 0.3);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_LT(r.length, 4.0);
  double off = 0;
  for (const auto &q : r.path) {
    EXPECT_GT((q - Eigen::Vector2d(1.5, 0)).norm(), 0.13);
    off = std::max(off, std::fabs(q.y()));
  }
  EXPECT_GT(off, 0.12);                 // ra ngoài vùng đã đi (thân 0,11 m) để vòng
  EXPECT_LE(off, pc.explore_band + 0.2);
}

TEST(Explore, PrefersKnownLoopOverShortcut) {
  // Vòng chữ nhật 3 × 1 m đã đi, chắn cạnh dưới: đường vòng đã biết (~5 m) rẻ hơn lấn ra vùng chưa đi
  TraversedGrid tg;
  tg.build({{{0, 0}, {3, 0}, {3, 1}, {0, 1}, {0, 0}}}, 0.05, 0.11, 0.05, 0.3);
  PlannerCfg pc;
  const TraversedGrid g = withObstacle(tg, pc.explore_band, {{1.5, 0.0}});
  const PlanResult r = planPath(g, {0, 0}, {3, 0}, pc, 0.05, 0.3);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_GT(r.length, 4.5);
  int ex = 0;
  for (const auto &q : r.path) {
    int i, j;
    ASSERT_TRUE(g.toCell(q, i, j));
    ex += !g.center.at<uchar>(j, i) && !g.footprint.at<uchar>(j, i);
  }
  EXPECT_EQ(ex, 0);   // không ô nào ngoài vùng đã đi
  // Đường vòng đã biết quá dài (vòng 3 × 12 m) -> chấp nhận lấn ra dải thăm dò
  TraversedGrid big;
  big.build({{{0, 0}, {3, 0}, {3, 12}, {0, 12}, {0, 0}}}, 0.05, 0.11, 0.05, 0.3);
  const PlanResult r2 = planPath(withObstacle(big, pc.explore_band, {{1.5, 0.0}}), {0, 0}, {3, 0}, pc, 0.05, 0.3);
  ASSERT_TRUE(r2.ok) << r2.why;
  EXPECT_LT(r2.length, 4.0);
}

TEST(ControllerBlocked, StuckBecomesBumpObstacle) {
  ControllerCfg cfg;
  Controller c(cfg);
  std::vector<Eigen::Vector2d> wps;
  for (int k = 1; k <= 20; k++) wps.emplace_back(0.15 * k, 0);
  c.start(wps, std::nullopt, 0);
  ControlInput in;
  in.localized = in.balancing = true;
  Pose2 p, bp;
  double t = 0;
  // Đi bình thường: không báo kẹt
  for (; t < 6; t += 0.05) {
    in.t = t, in.odom = p;
    const ControlOutput o = c.tick(in, 0.05);
    p = Pose2(p.x + o.v * 0.05, p.y, p.th);
  }
  EXPECT_EQ(c.state(), "following");
  EXPECT_FALSE(c.takeBump(bp));
  // Vướng vật (siêu âm không thấy): lệnh tiến nhưng xe đứng yên -> blocked trong ~2 cửa sổ, báo vật cản ảo một lần
  const double t_hit = t;
  for (; t < t_hit + 2 * cfg.bump_window + 0.5 && c.state() != "blocked"; t += 0.05) {
    in.t = t, in.odom = p;
    c.tick(in, 0.05);
  }
  EXPECT_EQ(c.state(), "blocked");
  EXPECT_NE(c.blockCause().find("Kẹt"), std::string::npos);
  ASSERT_TRUE(c.takeBump(bp));
  EXPECT_NEAR(bp.x, p.x, 1e-9);
  EXPECT_FALSE(c.takeBump(bp));
}

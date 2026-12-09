#include "slam/planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <queue>

namespace slam {

bool nearestFree(const TraversedGrid &g, const Eigen::Vector2d &p, double max_dist, int &ci, int &cj) {
  if (g.empty()) return false;
  int i0, j0;
  g.toCell(p, i0, j0);
  const int R = int(std::ceil(max_dist / g.res)) + 1;
  double best = std::numeric_limits<double>::infinity();
  for (int dj = -R; dj <= R; dj++)
    for (int di = -R; di <= R; di++) {
      const int i = i0 + di, j = j0 + dj;
      if (!g.free(i, j)) continue;
      const double d = (g.cellCenter(i, j) - p).norm();
      if (d < best) best = d, ci = i, cj = j;
    }
  return best <= max_dist + g.res;
}

PlanResult planPath(const TraversedGrid &g, const Eigen::Vector2d &start, const Eigen::Vector2d &goal,
                    const PlannerCfg &cfg, double center_tol, double start_snap) {
  PlanResult r;
  if (g.empty() || g.freeCells() == 0) {
    r.why = "Chưa có bản đồ vùng đã đi";
    return r;
  }
  const bool use_fp = cfg.footprint_cost > 0 && !g.footprint.empty() && g.footprint.size() == g.center.size();
  const bool use_un = !g.unknown.empty() && g.unknown.size() == g.center.size();
  const bool use_cost = !g.cost.empty() && g.cost.size() == g.center.size() && g.cost.type() == CV_32F;
  // 0 = chặn, 1 = center (đi bình thường), 2 = chỉ footprint (đắt), 3 = chưa biết (khi lập lại đường, đắt)
  auto kind = [&](int i, int j) -> int {
    if (i < 0 || j < 0 || i >= g.nx || j >= g.ny) return 0;
    if (g.center.at<uchar>(j, i)) return 1;
    if (use_fp && g.footprint.at<uchar>(j, i)) return 2;
    if (use_un && g.unknown.at<uchar>(j, i)) return 3;
    return 0;
  };
  // Dời điểm đầu / đích: ưu tiên ô đã đi (footprint tính xa thêm 1 ô, ô chưa biết thêm 5 ô)
  auto snap_pen = [&](int k) { return k == 2 ? g.res : k == 3 ? 5 * g.res : 0.0; };
  auto pass = [&](int i, int j) { return kind(i, j) != 0; };
  // Ô đi được gần nhất (ưu tiên vùng đã đi, xem snap_pen), lọc thêm bằng ok(i, j)
  auto nearest = [&](const Eigen::Vector2d &p, double max_dist, int &ci, int &cj, auto ok) {
    int i0, j0;
    g.toCell(p, i0, j0);
    const int R = int(std::ceil(max_dist / g.res)) + 1;
    double best = std::numeric_limits<double>::infinity(), best_d = 0;
    for (int dj = -R; dj <= R; dj++)
      for (int di = -R; di <= R; di++) {
        const int i = i0 + di, j = j0 + dj, k = kind(i, j);
        if (!k || !ok(i, j)) continue;
        const double d = (g.cellCenter(i, j) - p).norm();
        const double score = d + snap_pen(k);
        if (score < best) best = score, best_d = d, ci = i, cj = j;
      }
    return std::isfinite(best) && best_d <= max_dist + g.res;
  };
  auto any = [](int, int) { return true; };

  int si = 0, sj = 0, gi = 0, gj = 0;
  if (!nearest(start, start_snap > 0 ? start_snap : cfg.max_snap, si, sj, any)) {
    r.why = start_snap > 0 ? "Xe bị vật cản bao quanh / ngoài vùng đã đi" : "Xe đang ở ngoài vùng đã đi";
    return r;
  }
  const int N = g.nx * g.ny;
  auto idx = [&](int i, int j) { return j * g.nx + i; };
  static const int DI[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DJ[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  auto step_ok = [&](int ci, int cj, int k) {
    const int ni = ci + DI[k], nj = cj + DJ[k];
    if (!pass(ni, nj)) return false;
    return k < 4 || (pass(ci + DI[k], cj) && pass(ci, cj + DJ[k]));   // không cắt góc
  };
  // Vùng nối được với xe (BFS) -> đích chỉ dời vào vùng này
  std::vector<char> reach(N, 0);
  {
    std::vector<int> q{idx(si, sj)};
    reach[q[0]] = 1;
    for (size_t h = 0; h < q.size(); h++) {
      const int ci = q[h] % g.nx, cj = q[h] / g.nx;
      for (int k = 0; k < 8; k++) {
        if (!step_ok(ci, cj, k)) continue;
        const int n = idx(ci + DI[k], cj + DJ[k]);
        if (!reach[n]) reach[n] = 1, q.push_back(n);
      }
    }
  }
  // Đích dời vào ô gần nhất NỐI ĐƯỢC với xe; nhưng nếu ngay chỗ bấm là một vùng tách rời (gần hơn hẳn) thì báo lỗi
  // chứ không lặng lẽ đưa xe tới chỗ khác xa
  constexpr double kReachSlack = 0.25;   // m
  int ti = 0, tj = 0;
  const bool any_ok = nearest(goal, cfg.max_snap, ti, tj, any);
  if (!any_ok) {
    r.why = "Đích nằm ngoài vùng xe đã đi qua (xa hơn " + std::to_string(cfg.max_snap).substr(0, 4) + " m)";
    return r;
  }
  const bool reach_ok = nearest(goal, cfg.max_snap, gi, gj, [&](int i, int j) { return reach[idx(i, j)] != 0; });
  const double d_any = (g.cellCenter(ti, tj) - goal).norm();
  if (!reach_ok || (g.cellCenter(gi, gj) - goal).norm() > d_any + kReachSlack) {
    r.why = "Đích thuộc vùng đã đi KHÔNG nối với chỗ xe đang đứng (hai vùng tách rời" +
            std::string(reach_ok ? ", vùng nối được gần nhất cách đích " +
                                       std::to_string(int(std::lround((g.cellCenter(gi, gj) - goal).norm() * 100))) +
                                       " cm)"
                             : ")");
    return r;
  }
  r.start_snap = (g.cellCenter(si, sj) - start).norm();
  r.goal = g.cellCenter(gi, gj);
  r.goal_snap = (r.goal - goal).norm();

  // Phạt gần mép: khoảng cách tới ô chặn gần nhất của center_layer (distance transform), mong muốn ≥ center_tol + 1 ô
  cv::Mat dist;
  cv::Mat padded;
  cv::copyMakeBorder(g.center, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT, 0);
  cv::distanceTransform(padded, dist, cv::DIST_L2, 3);
  const double pref = center_tol + g.res;
  auto penalty = [&](int i, int j) {
    const double d = dist.at<float>(j + 1, i + 1) * g.res;
    return std::max(0.0, 1.0 - d / pref);
  };

  std::vector<double> cost(N, std::numeric_limits<double>::infinity());
  std::vector<int> parent(N, -1);
  std::vector<char> closed(N, 0);
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
  auto h = [&](int i, int j) { return std::hypot(double(i - gi), double(j - gj)) * g.res; };
  cost[idx(si, sj)] = 0;
  open.push({h(si, sj), idx(si, sj)});
  bool found = false;
  while (!open.empty()) {
    const int cur = open.top().second;
    open.pop();
    if (closed[cur]) continue;
    closed[cur] = 1;
    const int ci = cur % g.nx, cj = cur / g.nx;
    if (ci == gi && cj == gj) {
      found = true;
      break;
    }
    for (int k = 0; k < 8; k++) {
      if (!step_ok(ci, cj, k)) continue;
      const int ni = ci + DI[k], nj = cj + DJ[k];
      const int n = idx(ni, nj);
      if (closed[n]) continue;
      // center: phạt gần mép đường tâm; footprint / chưa biết: hệ số cố định; nhân thêm chi phí gần vật cản
      const int kn = kind(ni, nj);
      const double f = kn == 1 ? 1.0 + cfg.edge_weight * penalty(ni, nj)
                     : kn == 2 ? 1.0 + cfg.footprint_cost
                               : 1.0 + cfg.unknown_cost;
      const double step = (k < 4 ? 1.0 : M_SQRT2) * g.res * f * (use_cost ? g.cost.at<float>(nj, ni) : 1.0f);
      if (cost[cur] + step < cost[n]) {
        cost[n] = cost[cur] + step;
        parent[n] = cur;
        open.push({cost[n] + h(ni, nj), n});
      }
    }
  }
  if (!found) {   // không xảy ra vì đích đã nằm trong vùng nối được; giữ cho chắc
    r.why = "Không có đường nối trong vùng đã đi (hai vùng tách rời)";
    return r;
  }
  for (int c = idx(gi, gj); c >= 0; c = parent[c]) r.path.push_back(g.cellCenter(c % g.nx, c / g.nx));
  std::reverse(r.path.begin(), r.path.end());

  // Làm thưa thành waypoint cách nhau ~waypoint_spacing
  double acc = 0;
  for (size_t k = 1; k < r.path.size(); k++) {
    const double d = (r.path[k] - r.path[k - 1]).norm();
    r.length += d;
    acc += d;
    if (acc >= cfg.waypoint_spacing) {
      r.waypoints.push_back(r.path[k]);
      acc = 0;
    }
  }
  if (r.waypoints.empty() || (r.waypoints.back() - r.path.back()).norm() > 1e-9) r.waypoints.push_back(r.path.back());
  r.ok = true;
  return r;
}

}  // namespace slam

#pragma once
// M9: A* 8 hướng trên center_layer (+ footprint nếu footprint_cost > 0, + ô chưa biết g.unknown nếu có).
// Chi phí ô = độ dài × [center: 1 + edge_weight × phạt gần mép | footprint: 1 + footprint_cost |
//             chưa biết: 1 + unknown_cost] × g.cost (gần vật cản, nếu có).
// Đích được dời về ô đi được GẦN NHẤT MÀ NỐI ĐƯỢC VỚI XE (không dời vào một mẩu vùng tách rời).
#include <Eigen/Core>
#include <string>
#include <vector>

#include "slam/config.h"
#include "slam/traversed_grid.h"

namespace slam {

struct PlanResult {
  bool ok = false;
  std::string why;
  std::vector<Eigen::Vector2d> path;       // dày (tâm ô)
  std::vector<Eigen::Vector2d> waypoints;  // thưa ~waypoint_spacing, điểm cuối = đích (đã chọn ô trống)
  double length = 0;
  Eigen::Vector2d goal{0, 0};              // đích thực dùng (có thể đã dời về ô trống gần nhất)
  double goal_snap = 0, start_snap = 0;    // m đã dời
};

// start_snap > 0: giới hạn dời điểm đầu (lập lại đường khi bị chặn), ngược lại dùng cfg.max_snap
PlanResult planPath(const TraversedGrid &g, const Eigen::Vector2d &start, const Eigen::Vector2d &goal,
                    const PlannerCfg &cfg, double center_tol, double start_snap = -1);

// Ô trống (center) gần nhất trong bán kính max_dist (m). false nếu không có.
bool nearestFree(const TraversedGrid &g, const Eigen::Vector2d &p, double max_dist, int &ci, int &cj);

}  // namespace slam

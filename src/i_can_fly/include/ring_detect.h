// =============================================================================
// ring_detect.h —— 第五关「穿环」检测（header-only）
//
// 坐标系：odom 系（以起飞点为原点），换算：odom = world + (9.5, 4.0)
//
// 环的几何（来自 spawn_random.py 的 ring_sdf）：
//   四根方梁组成一个框，框面垂直于世界 x 轴，厚度 RING_TUBE = 0.105 m
//   内径 1.0 × 0.75，环心高度 1.2 m
//   随机范围：odom x ∈ [8.5, 11.0]，y ∈ [-1.3, 0.3]
//
// -----------------------------------------------------------------------------
// 关键：**先把点云转到机头坐标系再做判断**
//
//   点云是世界(odom)系，而飞机可能带偏航角 yaw。若直接在 world 系里按
//   "x 方向薄层"去切，机头一转，环在 x 方向的投影就被拉长，薄层会切歪。
//   所以这里把每个点做一次旋转：
//
//       d  = p - origin                       （相对飞机）
//       fx =  d.x·cosψ + d.y·sinψ             （前向）
//       fy = -d.x·sinψ + d.y·cosψ             （左向）
//       fz =  d.z                             （高度差）
//
//   之后所有窗口、直方图、包围盒都在 (fx, fy, fz) 里做，
//   最后把中心点再转回 odom 系返回，调用方不用关心 yaw。
//
// -----------------------------------------------------------------------------
// 四步过滤
//   ① 粗筛：|fz| < height_half，forward ∈ [fwd_min, fwd_max]，|fy| < lateral_half
//   ② 薄层：以 fx 中位数为环平面，只留 |fx - fx_med| < slab_half
//   ③ 横向连通段：fy 按 5 cm 分格，取点最多的连续段（允许 2 格空隙）
//   ④ 形态校验：厚度 / 中心空洞 / 宽高比
//
// 输出：x,y,z（odom 系环心）、width（横向跨度）、height（高度跨度）、
//       thickness（前向跨度）、hole_ratio（环心区域点占比）
// =============================================================================

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace ring_detect {

struct Result {
  bool valid = false;
  float x = 0.0f;            // 环心 x（odom）
  float y = 0.0f;            // 环心 y（odom）
  float z = 0.0f;            // 环心 z（odom）
  float width = 0.0f;        // 横向（左向）跨度，环 ≈ 1.21
  float height = 0.0f;       // 高度跨度，环 ≈ 0.96
  float thickness = 0.0f;    // 前向跨度，环 ≈ 0.105；偏航时会变大
  float hole_ratio = 1.0f;   // 环心区域点占比，真环应接近 0
  float forward = 0.0f;      // 环心相对飞机的前向距离（机头系）
  float lateral = 0.0f;      // 环心相对飞机的横向距离（机头系，左正）
  int points = 0;
  int coarse_points = 0;
};

//   cloud        : 世界系点云（odom）
//   origin_x/y/z : 飞机当前位置（odom）
//   yaw          : 飞机航向 [rad]（把点云转进机头系用）
//   forward_min/max : 前向搜索范围 [m]
//   lateral_half    : 横向搜索半宽 [m]
//   height_half     : 高度搜索半宽 [m]
//   slab_half       : 环平面薄层半厚 [m]
//   min_points      : 最少点数
inline Result detect(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                     float origin_x, float origin_y, float origin_z,
                     float yaw,
                     float forward_min = 0.5f, float forward_max = 8.0f,
                     float lateral_half = 2.0f,
                     float height_half = 1.0f,
                     float slab_half = 0.35f,
                     int min_points = 12) {
  Result r;

  const float c = std::cos(yaw);
  const float s = std::sin(yaw);

  // ---------------- ① 粗筛（同时转进机头系）----------------
  std::vector<float> fx_all, fy_all, fz_all;
  for (const auto& p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

    const float dx = p.x - origin_x;
    const float dy = p.y - origin_y;
    const float dz = p.z - origin_z;

    if (std::fabs(dz) > height_half) continue;                  // 高度窗口
    const float fx = dx * c + dy * s;                           // 前向
    const float fy = -dx * s + dy * c;                          // 左向
    if (fx < forward_min || fx > forward_max) continue;         // 前向窗口
    if (std::fabs(fy) > lateral_half) continue;                 // 横向窗口

    fx_all.push_back(fx);
    fy_all.push_back(fy);
    fz_all.push_back(dz);
  }

  r.coarse_points = static_cast<int>(fx_all.size());
  if (r.coarse_points < min_points) return r;

  // ---------------- ② 环平面薄层（前向中位数）----------------
  std::vector<float> tmp = fx_all;
  std::sort(tmp.begin(), tmp.end());
  const float fx_med = tmp[tmp.size() / 2];

  std::vector<float> fy_sel, fz_sel;
  float bx_min = std::numeric_limits<float>::max();
  float bx_max = std::numeric_limits<float>::lowest();
  for (size_t i = 0; i < fx_all.size(); i++) {
    if (std::fabs(fx_all[i] - fx_med) > slab_half) continue;
    fy_sel.push_back(fy_all[i]);
    fz_sel.push_back(fz_all[i]);
    if (fx_all[i] < bx_min) bx_min = fx_all[i];
    if (fx_all[i] > bx_max) bx_max = fx_all[i];
  }
  if (static_cast<int>(fy_sel.size()) < min_points) return r;

  // ---------------- ③ 横向连通段（5 cm 直方图）----------------
  const float BIN = 0.05f;
  const int n_bins = static_cast<int>((2.0f * lateral_half) / BIN) + 1;
  std::vector<int> hist(n_bins, 0);
  for (float fy : fy_sel) {
    int idx = static_cast<int>((fy + lateral_half) / BIN);
    if (idx < 0) idx = 0;
    if (idx >= n_bins) idx = n_bins - 1;
    hist[idx]++;
  }

  int best_start = -1, best_end = -1, best_sum = -1;
  int i = 0;
  while (i < n_bins) {
    while (i < n_bins && hist[i] == 0) i++;
    if (i >= n_bins) break;

    const int start = i;
    int last_nonzero = i;
    int sum = 0;
    while (i < n_bins && (i - last_nonzero) <= 2) {   // 允许 2 格空隙（环中间是空的）
      if (hist[i] > 0) { sum += hist[i]; last_nonzero = i; }
      i++;
    }
    if (sum > best_sum) { best_sum = sum; best_start = start; best_end = last_nonzero; }
  }
  if (best_start < 0) return r;

  const float lat_lo = -lateral_half + best_start * BIN;
  const float lat_hi = -lateral_half + (best_end + 1) * BIN;

  // ---------------- 包围盒 ----------------
  float by_min = std::numeric_limits<float>::max();
  float by_max = std::numeric_limits<float>::lowest();
  float bz_min = std::numeric_limits<float>::max();
  float bz_max = std::numeric_limits<float>::lowest();
  int cnt = 0;
  for (size_t k = 0; k < fy_sel.size(); k++) {
    if (fy_sel[k] < lat_lo - 1e-3f || fy_sel[k] > lat_hi + 1e-3f) continue;
    by_min = std::min(by_min, fy_sel[k]);
    by_max = std::max(by_max, fy_sel[k]);
    bz_min = std::min(bz_min, fz_sel[k]);
    bz_max = std::max(bz_max, fz_sel[k]);
    cnt++;
  }
  r.points = cnt;
  if (cnt < min_points) return r;

  const float fy_c = 0.5f * (by_min + by_max);
  const float fz_c = 0.5f * (bz_min + bz_max);
  const float fx_c = 0.5f * (bx_min + bx_max);

  r.width     = by_max - by_min;
  r.height    = bz_max - bz_min;
  r.thickness = bx_max - bx_min;
  r.forward   = fx_c;
  r.lateral   = fy_c;

  // ---------------- ④ 形态校验 ----------------
  // (a) 尺寸
  if (r.width  < 0.55f || r.width  > 2.00f) return r;
  if (r.height < 0.45f || r.height > 1.60f) return r;

  // (b) 中心空洞：环是空心框，环心附近应几乎没有点；
  //     门板 / 墙是实心的，中心点很多。
  int hole_cnt = 0;
  for (size_t k = 0; k < fy_sel.size(); k++) {
    if (std::fabs(fy_sel[k] - fy_c) < 0.30f && std::fabs(fz_sel[k] - fz_c) < 0.20f) hole_cnt++;
  }
  r.hole_ratio = fy_sel.empty() ? 1.0f
                                : static_cast<float>(hole_cnt) / static_cast<float>(fy_sel.size());
  if (r.hole_ratio > 0.25f) return r;

  // (c) 厚度：环框只有 0.105 m 厚。但机头带偏航 ψ 斜看时，前向投影会被拉长：
  //       期望厚度 ≈ 1.21·|sinψ| + 0.105·|cosψ|
  //     所以阈值随 |yaw| 放宽，否则偏航时会把真环误杀。
  const float expected_t = 1.21f * std::fabs(std::sin(yaw)) + 0.105f * std::fabs(std::cos(yaw));
  const float t_limit = expected_t + 0.25f;
  if (r.thickness > t_limit) return r;

  // (d) 宽高比：环 1.21/0.96 ≈ 1.26
  const float ratio = r.width / r.height;
  if (ratio < 0.90f || ratio > 1.80f) return r;

  // ---------------- 转回 odom 系 ----------------
  r.x = origin_x + fx_c * c - fy_c * s;
  r.y = origin_y + fx_c * s + fy_c * c;
  r.z = origin_z + fz_c;

  r.valid = true;
  return r;
}

// 是否已对准环心（横向 + 高度）
inline bool aligned(float plane_x, float plane_y, float plane_z,
                    const Result& ring, float tol_xy = 0.15f, float tol_z = 0.12f) {
  if (!ring.valid) return false;
  const float dx = plane_x - ring.x;
  const float dy = plane_y - ring.y;
  const float dz = plane_z - ring.z;
  return std::sqrt(dx * dx + dy * dy) < tol_xy && std::fabs(dz) < tol_z;
}

}  // namespace ring_detect

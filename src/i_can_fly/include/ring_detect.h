// =============================================================================
// ring_detect.h —— 第五关「穿环」检测（header-only）
//
// 坐标系：odom 系（以起飞点为原点），换算：odom = world + (9.5, 4.0)
//
// 环的几何（spawn_random.py / ring_sdf）：
//   四根方梁组成方框，框面垂直于世界 x 轴，厚度 RING_TUBE = 0.105 m
//   内径 1.0 × 0.75，环心离地 1.20 m
//   随机范围：odom x ∈ [8.5, 11.0]，y ∈ [-1.3, 0.3]
//
// -----------------------------------------------------------------------------
// 为什么需要"多候选 + 打分"
//
//   环区两侧各有一面 4 × 0.2 × 2 m 的内墙（odom y = +1.0 / -2.1）。
//   它们进入粗筛后，点数是环的十倍以上，于是：
//     · 用"全部点中位数"定环平面 → 落在墙的中段，环不在薄层里 → 检测必失败
//     · 用"点最多的那一格"定平面   → 同样可能落在墙上
//   所以这里枚举前 K 个候选平面，逐个做完整判断，用"像不像环"打分：
//     · 墙的候选：横向只有 0.2 m 厚 → 尺寸检查直接否掉
//     · 环的候选：宽 ≈1.21、高 ≈0.96、中心空洞、厚度 ≈0.105 → 通过并得分
//
// -----------------------------------------------------------------------------
// 四步 + 候选循环
//   ① 粗筛：|fz| < height_half，forward ∈ [fwd_min, fwd_max]，|fy| < lateral_half
//   ② 候选平面：前向直方图取前 K 个峰
//   ③ 每个候选：薄层 → 横向连通段 → 包围盒
//   ④ 形态校验：尺寸 / 中心空洞 / 厚度（随 yaw 放宽）/ 宽高比
//   打分：hole_ratio 越低越好，宽度越接近 1.21 越好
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
  float width = 0.0f;        // 横向跨度，环 ≈ 1.21
  float height = 0.0f;       // 高度跨度，环 ≈ 0.96
  float thickness = 0.0f;    // 前向跨度，环 ≈ 0.105（偏航时变大）
  float hole_ratio = 1.0f;   // 环心区域点占比，真环应接近 0
  float forward = 0.0f;      // 环心相对飞机的前向距离（机头系）
  float lateral = 0.0f;      // 环心相对飞机的横向距离（机头系）
  int points = 0;
  int coarse_points = 0;
  int candidates = 0;        // 尝试过的候选平面数
};

namespace detail_ {

// 在给定"环平面"上做一次完整判断
// 会遍历所有横向连通段，逐段体检，挑最像环的那一段
inline bool evaluate(const std::vector<float>& fx_all,
                     const std::vector<float>& fy_all,
                     const std::vector<float>& fz_all,
                     float fx_plane, float slab_half, float lateral_half,
                     float yaw, int min_points, Result& out) {
  const float BIN = 0.05f;

  // ---- 薄层 ----
  std::vector<float> fx_sel, fy_sel, fz_sel;
  for (size_t i = 0; i < fx_all.size(); i++) {
    if (std::fabs(fx_all[i] - fx_plane) > slab_half) continue;
    fx_sel.push_back(fx_all[i]);
    fy_sel.push_back(fy_all[i]);
    fz_sel.push_back(fz_all[i]);
  }
  if (static_cast<int>(fy_sel.size()) < min_points) return false;

  // ---- 横向直方图 + 找出所有连通段 ----
  const int n_bins = static_cast<int>((2.0f * lateral_half) / BIN) + 1;
  std::vector<int> hist(n_bins, 0);
  for (float fy : fy_sel) {
    int idx = static_cast<int>((fy + lateral_half) / BIN);
    if (idx < 0) idx = 0;
    if (idx >= n_bins) idx = n_bins - 1;
    hist[idx]++;
  }

  struct Run { int s, e, sum; };
  std::vector<Run> runs;
  int i = 0;
  while (i < n_bins) {
    while (i < n_bins && hist[i] == 0) i++;
    if (i >= n_bins) break;
    const int st = i;
    int last_nonzero = i;
    int sum = 0;
    while (i < n_bins && (i - last_nonzero) <= 2) {
      if (hist[i] > 0) { sum += hist[i]; last_nonzero = i; }
      i++;
    }
    runs.push_back({st, last_nonzero, sum});
  }
  if (runs.empty()) return false;

  // ---- 逐段体检 ----
  bool any = false;
  float best_score = 1e9f;
  Result best;

  for (const Run& run : runs) {
    const float lat_lo = -lateral_half + run.s * BIN;
    const float lat_hi = -lateral_half + (run.e + 1) * BIN;

    float by_min = std::numeric_limits<float>::max();
    float by_max = std::numeric_limits<float>::lowest();
    float bz_min = std::numeric_limits<float>::max();
    float bz_max = std::numeric_limits<float>::lowest();
    float bx_min = std::numeric_limits<float>::max();
    float bx_max = std::numeric_limits<float>::lowest();
    int cnt = 0;

    for (size_t k = 0; k < fy_sel.size(); k++) {
      if (fy_sel[k] < lat_lo - 1e-3f || fy_sel[k] > lat_hi + 1e-3f) continue;
      by_min = std::min(by_min, fy_sel[k]);
      by_max = std::max(by_max, fy_sel[k]);
      bz_min = std::min(bz_min, fz_sel[k]);
      bz_max = std::max(bz_max, fz_sel[k]);
      bx_min = std::min(bx_min, fx_sel[k]);
      bx_max = std::max(bx_max, fx_sel[k]);
      cnt++;
    }
    if (cnt < min_points) continue;

    const float fy_c = 0.5f * (by_min + by_max);
    const float fz_c = 0.5f * (bz_min + bz_max);
    const float fx_c = 0.5f * (bx_min + bx_max);

    Result r;
    r.width     = by_max - by_min;
    r.height    = bz_max - bz_min;
    r.thickness = bx_max - bx_min;
    r.points    = cnt;

    // 尺寸
    if (r.width < 0.55f || r.width > 2.00f) continue;
    if (r.height < 0.45f || r.height > 1.60f) continue;

    // 中心空洞
    int hole_cnt = 0;
    for (size_t k = 0; k < fy_sel.size(); k++) {
      if (fy_sel[k] < lat_lo - 1e-3f || fy_sel[k] > lat_hi + 1e-3f) continue;
      if (std::fabs(fy_sel[k] - fy_c) < 0.30f && std::fabs(fz_sel[k] - fz_c) < 0.20f) hole_cnt++;
    }
    r.hole_ratio = static_cast<float>(hole_cnt) / static_cast<float>(cnt);
    if (r.hole_ratio > 0.25f) continue;

    // 厚度：环框 0.105；偏航时前向投影变长 -> 阈值放宽
    const float expected_t =
        1.21f * std::fabs(std::sin(yaw)) + 0.105f * std::fabs(std::cos(yaw));
    if (r.thickness > expected_t + 0.25f) continue;

    // 宽高比
    const float ratio = r.width / r.height;
    if (ratio < 0.90f || ratio > 1.80f) continue;

    const float score = r.hole_ratio + 0.20f * std::fabs(r.width - 1.21f);
    if (score < best_score) {
      best_score = score;
      best = r;
      best.forward = fx_c;
      best.lateral = fy_c;
      best.z = fz_c;
      best.x = fx_c;   // 暂存机头系，调用方转回 odom
      best.y = fy_c;
      any = true;
    }
  }

  if (!any) return false;
  out = best;
  return true;
}

}  // namespace detail_

//   cloud        : 世界系点云（odom）
//   origin_x/y/z : 飞机当前位置（odom）
//   yaw          : 飞机航向 [rad]
//   forward_min/max : 前向搜索范围 [m]
//   lateral_half    : 横向搜索半宽 [m]
//   height_half     : 高度搜索半宽 [m]
//   slab_half       : 环平面薄层半厚 [m]
//   min_points      : 最少点数
inline Result detect(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                     float origin_x, float origin_y, float origin_z,
                     float yaw,
                     float forward_min = 0.5f, float forward_max = 8.0f,
                     float lateral_half = 1.40f,
                     float height_half = 0.60f,
                     float slab_half = 0.35f,
                     int min_points = 12) {
  Result none;

  const float c = std::cos(yaw);
  const float s = std::sin(yaw);

  // ---------------- ① 粗筛（转进机头系）----------------
  std::vector<float> fx_all, fy_all, fz_all;
  for (const auto& p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

    const float dx = p.x - origin_x;
    const float dy = p.y - origin_y;
    const float dz = p.z - origin_z;
    if (std::fabs(dz) > height_half) continue;

    const float fx = dx * c + dy * s;
    const float fy = -dx * s + dy * c;
    if (fx < forward_min || fx > forward_max) continue;
    if (std::fabs(fy) > lateral_half) continue;

    fx_all.push_back(fx);
    fy_all.push_back(fy);
    fz_all.push_back(dz);
  }
  none.coarse_points = static_cast<int>(fx_all.size());
  if (none.coarse_points < min_points) return none;

  // ---------------- ② 候选平面：前向直方图前 K 个峰 ----------------
  const float FBIN = 0.25f;
  const int fn = static_cast<int>((forward_max - forward_min) / FBIN) + 1;
  std::vector<int> fhist(fn, 0);
  for (float v : fx_all) {
    int idx = static_cast<int>((v - forward_min) / FBIN);
    if (idx < 0) idx = 0;
    if (idx >= fn) idx = fn - 1;
    fhist[idx]++;
  }

  // 用"突出度"而不是"绝对点数"排序：
  //   环 = 薄片 -> 一格很高、两侧邻居接近 0，突出度大
  //   墙 = 大板 -> 每格都差不多，突出度接近 0
  std::vector<float> prom(fn, 0.0f);
  for (int k = 0; k < fn; ++k) {
    float nb_max = 0.0f;
    for (int d = -2; d <= 2; ++d) {
      if (d == 0) continue;
      const int j = k + d;
      if (j < 0 || j >= fn) continue;
      nb_max = std::max(nb_max, static_cast<float>(fhist[j]));
    }
    prom[k] = static_cast<float>(fhist[k]) - nb_max;
  }

  std::vector<int> order(fn);
  for (int k = 0; k < fn; ++k) order[k] = k;
  std::sort(order.begin(), order.end(),
            [&](int a, int b) { return prom[a] > prom[b]; });

  const int K = std::min(6, fn);
  Result best;
  float best_score = 1e9f;

  for (int t = 0; t < K; ++t) {
    if (prom[order[t]] < 8.0f) break;   // 突出度太低 -> 不是薄片
    const float fx_plane = forward_min + (order[t] + 0.5f) * FBIN;

    Result r;
    if (!detail_::evaluate(fx_all, fy_all, fz_all, fx_plane,
                           slab_half, lateral_half, yaw, min_points, r)) {
      none.candidates = t + 1;
      continue;
    }
    none.candidates = t + 1;

    const float score = r.hole_ratio + 0.20f * std::fabs(r.width - 1.21f);
    if (score < best_score) {
      best_score = score;
      best = r;
    }
  }

  if (best.points == 0) return none;

  // ---------------- 转回 odom ----------------
  const float fx_c = best.x;
  const float fy_c = best.y;
  const float fz_c = best.z;
  best.x = origin_x + fx_c * c - fy_c * s;
  best.y = origin_y + fx_c * s + fy_c * c;
  best.z = origin_z + fz_c;
  best.valid = true;
  best.coarse_points = none.coarse_points;
  best.candidates = none.candidates;
  return best;
}

// 是否已对准环心
inline bool aligned(float plane_x, float plane_y, float plane_z,
                    const Result& ring, float tol_xy = 0.15f, float tol_z = 0.12f) {
  if (!ring.valid) return false;
  const float dx = plane_x - ring.x;
  const float dy = plane_y - ring.y;
  const float dz = plane_z - ring.z;
  return std::sqrt(dx * dx + dy * dy) < tol_xy && std::fabs(dz) < tol_z;
}

}  // namespace ring_detect

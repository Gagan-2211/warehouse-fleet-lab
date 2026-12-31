#include "wdl_perception/tote_pose.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <unordered_map>

namespace wdl
{
namespace
{
using V3 = Eigen::Vector3d;
using Iso = Eigen::Isometry3d;

struct Closest {V3 point, normal; double dist; bool face;};

// Nearest point on the surface of the box union, for a point in the tote frame.
Closest closest(const V3 & p, const std::vector<Box> & boxes)
{
  Closest best{V3::Zero(), V3::UnitZ(), std::numeric_limits<double>::infinity(), false};
  for (const auto & b : boxes) {
    const V3 q = p - b.center, over = q.cwiseAbs() - b.half;
    int axis; over.maxCoeff(&axis);
    V3 n = V3::Zero(); n[axis] = q[axis] < 0 ? -1 : 1;
    V3 c = q.cwiseMax(-b.half).cwiseMin(b.half);
    if (over[axis] < 0) {c[axis] = n[axis] * b.half[axis];}      // inside: push out to the nearest face
    const double d = (q - c).norm();
    if (d < best.dist) {
      best = {c + b.center, n, d, (over.array() > 0).count() <= 1};
    }
  }
  return best;
}

Iso step(const Eigen::Matrix<double, 6, 1> & x)
{
  Iso t = Iso::Identity();
  const V3 w = x.head<3>();
  if (w.norm() > 1e-12) {t.linear() = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();}
  t.translation() = x.tail<3>();
  return t;
}

// Gauss-Newton on base_T_tote. Face points use point-to-plane residuals, edge points use point-to-point.
double refine(Iso & T, const std::vector<V3> & pts, const std::vector<Box> & boxes)
{
  double rms = 1;
  for (const double gate : {0.12, 0.12, 0.10, 0.08, 0.06, 0.05, 0.04, 0.03, 0.03, 0.025, 0.02, 0.02, 0.02, 0.02}) {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Identity() * 1e-6;
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    const Iso inv = T.inverse();
    double sum = 0; int n = 0;
    for (const V3 & pw : pts) {
      const V3 p = inv * pw;
      const Closest c = closest(p, boxes);
      if (c.dist > gate) {continue;}
      sum += c.dist * c.dist; ++n;
      // The update moves the point by -(w x p + t) in the tote frame.
      const auto add = [&](const V3 & dir) {
          Eigen::Matrix<double, 6, 1> J;
          J << p.cross(dir), dir;
          H += J * J.transpose(); g += J * dir.dot(p - c.point);
        };
      if (c.face) {add(c.normal);} else {for (int i = 0; i < 3; ++i) {add(V3::Unit(i));}}
    }
    if (n < 30) {return 1;}
    rms = std::sqrt(sum / n);
    T = T * step(H.ldlt().solve(g));
  }
  return rms;
}

// Fraction of model surface that should be visible and really is there. Seeing through the model counts against it.
// parts: the weakest confirmation among the asymmetric boxes. Heading is only trusted if at least one of them is seen
// where the pose predicts it and none is contradicted; 0 when there is no evidence either way.
double coverage(
  double & parts, const Iso & cam_T_tote, const std::vector<Box> & boxes, const float * depth, int W, int Hh, const Intrinsics & k,
  double tol)
{
  struct S {int u, v; double z; size_t box;};
  std::vector<S> samples;
  std::unordered_map<int, double> zbuf;
  const double cell = 0.02; const int px = 6;
  for (size_t bi = 0; bi < boxes.size(); ++bi) {
    const Box & b = boxes[bi];
    for (int a = 0; a < 3; ++a) {
      const int i = (a + 1) % 3, j = (a + 2) % 3;
      for (int s : {-1, 1}) {
        V3 n = V3::Zero(); n[a] = s;
        const V3 nc = cam_T_tote.linear() * n;
        for (double x = -b.half[i] + cell / 2; x < b.half[i]; x += cell) {
          for (double y = -b.half[j] + cell / 2; y < b.half[j]; y += cell) {
            V3 q; q[a] = s * b.half[a]; q[i] = x; q[j] = y;
            const V3 c = cam_T_tote * (q + b.center);
            if (c.z() < 0.1 || nc.dot(c.normalized()) > -0.15) {continue;}   // facing away or grazing
            const int u = static_cast<int>(std::lround(k.fx * c.x() / c.z() + k.cx));
            const int v = static_cast<int>(std::lround(k.fy * c.y() / c.z() + k.cy));
            if (u < 0 || v < 0 || u >= W || v >= Hh) {continue;}
            samples.push_back({u, v, c.z(), bi});
            auto [it, fresh] = zbuf.try_emplace((v / px) * 10000 + u / px, c.z());
            if (!fresh) {it->second = std::min(it->second, c.z());}
          }
        }
      }
    }
  }
  double hit = 0, miss = 0, hidden = 0;
  std::vector<std::pair<int, int>> per(boxes.size());
  for (const auto & s : samples) {
    if (s.z > zbuf[(s.v / px) * 10000 + s.u / px] + 0.04) {continue;}        // hidden by the model itself
    const double d = depth[s.v * W + s.u];
    if (!std::isfinite(d) || d <= 0) {continue;}
    if (d > s.z + tol) {++miss; ++per[s.box].second;} else if (d < s.z - tol) {++hidden;} else {++hit; ++per[s.box].first;}
  }
  parts = 0; bool seen = false;
  for (size_t i = 1; i < per.size(); ++i) {
    const int n = per[i].first + per[i].second;
    if (n < 12) {continue;}
    const double r = static_cast<double>(per[i].first) / n;
    parts = seen ? std::min(parts, r) : r; seen = true;
  }
  return hit + miss + hidden < 40 ? 0 : hit / (hit + miss + 0.4 * hidden);
}
void gather(
  std::vector<V3> & pts, std::vector<double> & zs, const float * depth, int width, int height, const Intrinsics & k,
  const Iso & base_T_cam, const ToteParams & p)
{
  for (int v = 0; v < height; v += p.stride) {
    for (int u = 0; u < width; u += p.stride) {
      const double z = depth[v * width + u];
      if (!std::isfinite(z) || z < p.min_depth || z > p.max_depth) {continue;}
      const V3 w = base_T_cam * V3((u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z);
      if (w.z() < p.support_height + 0.02 || w.z() > p.max_z || w.x() < p.min_x || w.x() > p.max_x ||
        std::abs(w.y()) > p.max_abs_y) {continue;}
      pts.push_back(w); zs.push_back(z);
    }
  }
}
}  // namespace

ToteResult estimate_tote(
  const float * depth, int width, int height, const Intrinsics & k, const Iso & base_T_cam, const ToteParams & p)
{
  ToteResult out;
  std::vector<V3> pts; std::vector<double> zs;
  gather(pts, zs, depth, width, height, k, base_T_cam, p);
  if (static_cast<int>(pts.size()) < p.min_points) {out.reason = "too few points above the pallet"; return out;}

  // Cluster on a floor-plane grid.
  const int nx = static_cast<int>((p.max_x - p.min_x) / p.cell) + 1, ny = static_cast<int>(2 * p.max_abs_y / p.cell) + 1;
  cv::Mat occ = cv::Mat::zeros(ny, nx, CV_8U), labels;
  const auto cell = [&](const V3 & w) {
      return cv::Point(static_cast<int>((w.x() - p.min_x) / p.cell), static_cast<int>((w.y() + p.max_abs_y) / p.cell));
    };
  for (const auto & w : pts) {occ.at<uchar>(cell(w)) = 255;}
  const int count = cv::connectedComponents(occ, labels, 8);
  std::vector<std::vector<int>> clusters(count);
  for (size_t i = 0; i < pts.size(); ++i) {clusters[labels.at<int>(cell(pts[i]))].push_back(static_cast<int>(i));}
  std::sort(clusters.begin(), clusters.end(), [](const auto & a, const auto & b) {return a.size() > b.size();});

  struct Hyp {Iso T; double score, cover, fit, rms, depth; int n; double parts;};
  std::vector<Hyp> hyps;
  const Iso cam_T_base = base_T_cam.inverse();
  for (size_t ci = 0; ci < std::min<size_t>(4, clusters.size()); ++ci) {
    const auto & c = clusters[ci];
    if (static_cast<int>(c.size()) < p.min_points) {break;}
    std::vector<V3> q; std::vector<cv::Point2f> xy; std::vector<double> dz;
    const size_t skip = std::max<size_t>(1, c.size() / p.max_points);
    for (size_t i = 0; i < c.size(); i += skip) {
      q.push_back(pts[c[i]]); xy.emplace_back(q.back().x(), q.back().y()); dz.push_back(zs[c[i]]);
    }
    const cv::RotatedRect r = cv::minAreaRect(xy);
    if (std::max(r.size.width, r.size.height) > 1.1f) {continue;}              // wall or shelf, not a tote
    std::nth_element(dz.begin(), dz.begin() + dz.size() / 2, dz.end());
    for (int h = 0; h < 4; ++h) {
      Iso T = Iso::Identity();
      T.linear() = Eigen::AngleAxisd(r.angle * M_PI / 180 + h * M_PI / 2, V3::UnitZ()).toRotationMatrix();
      T.translation() = V3(r.center.x, r.center.y, p.support_height + p.boxes.front().half.z());
      const double rms = refine(T, q, p.boxes);
      const double tilt = std::acos(std::clamp(T.linear()(2, 2), -1.0, 1.0));
      if (rms >= 1 || !T.matrix().allFinite() || tilt > 0.6) {continue;}
      const Iso inv = T.inverse();
      int good = 0;
      for (const auto & w : q) {good += closest(inv * w, p.boxes).dist < p.surface_tol * 0.7;}
      double parts = 0;
      const double cover = coverage(parts, cam_T_base * T, p.boxes, depth, width, height, k, p.surface_tol);
      Hyp y{T, 0, cover, static_cast<double>(good) / q.size(), rms, dz[dz.size() / 2], static_cast<int>(c.size()), parts};
      y.score = y.cover * y.fit;
      hyps.push_back(y);
    }
  }
  if (hyps.empty()) {out.reason = "no tote-sized cluster"; return out;}
  const Hyp best = *std::max_element(hyps.begin(), hyps.end(), [](const Hyp & a, const Hyp & b) {return a.score < b.score;});
  double rival = 0;                                                             // best clearly different answer
  for (const auto & y : hyps) {
    const Iso d = best.T.inverse() * y.T;
    if (Eigen::AngleAxisd(d.linear()).angle() > 0.5 || d.translation().norm() > 0.15) {rival = std::max(rival, y.score);}
  }
  out.base_T_tote = best.T; out.coverage = best.cover; out.data_fit = best.fit; out.rms = best.rms;
  out.median_depth = best.depth; out.points = best.n; out.margin = best.score - rival;
  out.parts = best.parts;
  out.confidence = best.score * std::clamp(out.margin / 0.05, 0.0, 1.0) * std::clamp((best.parts - 0.3) / 0.4, 0.0, 1.0);
  out.ok = true;
  return out;
}

ToteResult refine_tote(
  const float * depth, int width, int height, const Intrinsics & k, const Iso & base_T_cam, const Iso & init, const ToteParams & p)
{
  ToteResult out;
  std::vector<V3> all, q; std::vector<double> zs, dz;
  gather(all, zs, depth, width, height, k, base_T_cam, p);
  const Iso from = init.inverse();
  for (size_t i = 0; i < all.size(); ++i) {if (closest(from * all[i], p.boxes).dist < 0.10) {q.push_back(all[i]); dz.push_back(zs[i]);}}
  if (static_cast<int>(q.size()) < p.min_points) {out.reason = "too few points near the initial pose"; return out;}
  out.points = static_cast<int>(q.size());
  std::nth_element(dz.begin(), dz.begin() + dz.size() / 2, dz.end()); out.median_depth = dz[dz.size() / 2];
  const size_t skip = std::max<size_t>(1, q.size() / p.max_points); size_t m = 0;
  for (size_t i = 0; i < q.size(); i += skip) {q[m++] = q[i];}
  q.resize(m);
  Iso T = init; out.rms = refine(T, q, p.boxes);
  if (out.rms >= 1 || !T.matrix().allFinite()) {out.reason = "refinement diverged"; return out;}
  const Iso inv = T.inverse(); int good = 0;
  for (const auto & w : q) {good += closest(inv * w, p.boxes).dist < p.surface_tol * 0.7;}
  out.data_fit = static_cast<double>(good) / q.size();
  out.coverage = coverage(out.parts, base_T_cam.inverse() * T, p.boxes, depth, width, height, k, p.surface_tol);
  out.base_T_tote = T; out.confidence = out.coverage * out.data_fit * std::clamp((out.parts - 0.3) / 0.4, 0.0, 1.0); out.ok = true;
  return out;
}
}  // namespace wdl

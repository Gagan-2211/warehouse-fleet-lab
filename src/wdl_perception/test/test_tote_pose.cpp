#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include "wdl_perception/tote_pose.hpp"

using namespace wdl;
using V3 = Eigen::Vector3d;
using Iso = Eigen::Isometry3d;

// Synthetic ray-cast depth images: checks the algorithm, not real or simulator sensor performance.
struct Scene
{
  int w{640}, h{480};
  Intrinsics k{522.19, 522.19, 320.5, 240.5};
  Iso cam{Iso::Identity()};
  std::vector<std::pair<Iso, Box>> solids;
  double noise{0.002};
  std::mt19937 rng{3};

  Scene()
  {
    Eigen::Matrix3d opt; opt << 0, 0, 1, -1, 0, 0, 0, -1, 0;             // optical axes in a level camera frame
    cam.linear() = Eigen::AngleAxisd(0.70, V3::UnitY()).toRotationMatrix() * opt;
    cam.translation() = V3(0.246, 0.022, 0.989);
  }
  void add_tote(const Iso & T) {for (const auto & b : ToteParams().boxes) {solids.emplace_back(T, b);}}
  void add_pallet(double x, double y, double yaw)
  {
    Iso T = Iso::Identity(); T.linear() = Eigen::AngleAxisd(yaw, V3::UnitZ()).toRotationMatrix();
    T.translation() = V3(x, y, 0.072); solids.push_back({T, {V3::Zero(), {0.4, 0.6, 0.072}}});
  }
  std::vector<float> render()
  {
    std::normal_distribution<double> n(0, noise);
    std::vector<float> d(w * h, std::numeric_limits<float>::quiet_NaN());
    for (int v = 0; v < h; ++v) {
      for (int u = 0; u < w; ++u) {
        const V3 ray = cam.linear() * V3((u - k.cx) / k.fx, (v - k.cy) / k.fy, 1), o = cam.translation();
        double best = ray.z() < 0 ? -o.z() / ray.z() : 1e9;               // floor
        for (const auto & [T, b] : solids) {
          const Iso inv = T.inverse();
          const V3 ro = inv * o - b.center, rd = inv.linear() * ray;
          double lo = 0, hi = 1e9;
          for (int a = 0; a < 3; ++a) {
            double t1 = (-b.half[a] - ro[a]) / rd[a], t2 = (b.half[a] - ro[a]) / rd[a];
            if (t1 > t2) {std::swap(t1, t2);}
            lo = std::max(lo, t1); hi = std::min(hi, t2);
          }
          if (lo < hi) {best = std::min(best, lo);}
        }
        if (best < 8) {d[v * w + u] = static_cast<float>(best + n(rng));}
      }
    }
    return d;
  }
  ToteResult run() {const auto d = render(); return estimate_tote(d.data(), w, h, k, cam, ToteParams());}
};

static Iso tote(double x, double y, double yaw, double roll, double pitch)
{
  Iso T = Iso::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, V3::UnitZ()) * Eigen::AngleAxisd(pitch, V3::UnitY()) *
    Eigen::AngleAxisd(roll, V3::UnitX())).toRotationMatrix();
  T.translation() = V3(x, y, 0);
  double low = 1e9;
  for (const auto & b : ToteParams().boxes) {
    for (int i = 0; i < 8; ++i) {
      const V3 s(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1);
      low = std::min(low, (T.linear() * (b.center + s.cwiseProduct(b.half))).z());
    }
  }
  T.translation().z() = 0.145 - low;
  return T;
}

TEST(TotePose, RecoversTilted6DPosesWithoutFlips)
{
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> u(-1, 1);
  std::vector<double> pos, rot; int confident = 0;
  const int n = 60;
  for (int i = 0; i < n; ++i) {
    const Iso gt = tote(1.45 + 0.5 * u(rng), 0.2 * u(rng), 0.4 * u(rng), 0.14 * u(rng), 0.14 * u(rng));
    Scene s; s.rng.seed(i); s.add_pallet(gt.translation().x(), gt.translation().y(), 0); s.add_tote(gt);
    const ToteResult r = s.run();
    ASSERT_TRUE(r.ok) << r.reason;
    if (r.confidence < 0.5) {continue;}
    ++confident;
    const Iso d = gt.inverse() * r.base_T_tote;
    pos.push_back(d.translation().norm()); rot.push_back(Eigen::AngleAxisd(d.linear()).angle());
  }
  std::sort(pos.begin(), pos.end()); std::sort(rot.begin(), rot.end());
  std::cout << "synthetic: confident " << confident << "/" << n << " median " << pos[pos.size() / 2] << " m "
            << rot[rot.size() / 2] << " rad, worst " << pos.back() << " m " << rot.back() << " rad\n";
  EXPECT_GE(confident, n * 9 / 10);
  EXPECT_LT(pos.back(), 0.03); EXPECT_LT(rot.back(), 0.10);
}

TEST(TotePose, EmptySceneGivesNoPose)
{
  Scene s; s.add_pallet(1.5, 0, 0);
  EXPECT_FALSE(s.run().ok);
}

TEST(TotePose, AllInvalidDepthGivesNoPose)
{
  const Scene s; std::vector<float> d(s.w * s.h, std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(estimate_tote(d.data(), s.w, s.h, s.k, s.cam, ToteParams()).ok);
  std::fill(d.begin(), d.end(), 0.0f);
  EXPECT_FALSE(estimate_tote(d.data(), s.w, s.h, s.k, s.cam, ToteParams()).ok);
}

TEST(TotePose, SymmetricBoxIsNotConfident)
{
  // Same body without the asymmetric parts: heading is ambiguous, so confidence must stay below the 0.5 gate.
  Scene s; s.add_pallet(1.5, 0, 0);
  s.solids.push_back({tote(1.5, 0, 0.1, 0, 0), ToteParams().boxes.front()});
  const ToteResult r = s.run();
  std::cout << "symmetric box: confidence " << r.confidence << " cover " << r.coverage << " fit " << r.data_fit
            << " margin " << r.margin << "\n";
  EXPECT_LT(r.confidence, 0.5);
}

TEST(TotePose, ClutterBesideAndInFrontIsHandled)
{
  Scene s; const Iso gt = tote(1.6, 0.05, 0.1, 0.05, -0.05); s.add_pallet(1.6, 0.05, 0.1); s.add_tote(gt);
  Iso c = Iso::Identity(); c.translation() = V3(1.6, 0.57, 0.25); s.solids.push_back({c, {V3::Zero(), {0.1, 0.06, 0.106}}});
  c.translation() = V3(1.24, 0.1, 0.19); s.solids.push_back({c, {V3::Zero(), {0.025, 0.08, 0.05}}});
  const ToteResult r = s.run();
  ASSERT_TRUE(r.ok);
  std::cout << "clutter: confidence " << r.confidence << "\n";
  EXPECT_GT(r.confidence, 0.5); EXPECT_LT((gt.inverse() * r.base_T_tote).translation().norm(), 0.03);
}

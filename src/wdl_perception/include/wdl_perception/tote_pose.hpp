#pragma once
// Markerless rigid 6D pose of a known box-union object from one calibrated depth image. No ROS types.
#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace wdl
{
struct Box {Eigen::Vector3d center, half;};
struct Intrinsics {double fx, fy, cx, cy;};

struct ToteParams
{
  std::vector<Box> boxes{                                  // same numbers as wdl_sim/config/tote.yaml
    {{0, 0, 0}, {0.20, 0.30, 0.14}}, {{-0.08, 0.17, 0.19}, {0.10, 0.11, 0.05}}, {{-0.23, -0.18, -0.04}, {0.03, 0.08, 0.06}}};
  double support_height{0.144};                            // pallet top above the floor
  double min_x{0.4}, max_x{3.2}, max_abs_y{1.3}, max_z{0.95};
  double min_depth{0.3}, max_depth{4.0};
  int stride{3}, min_points{120}, max_points{1500};
  double cell{0.025};                                      // clustering grid
  double surface_tol{0.015};
};

struct ToteResult
{
  bool ok{false};
  Eigen::Isometry3d base_T_tote{Eigen::Isometry3d::Identity()};
  double confidence{0}, coverage{0}, data_fit{0}, margin{0}, parts{0}, rms{0}, median_depth{0};
  int points{0};
  std::string reason;
};

// depth: row-major metres along the optical axis; NaN, inf and <= 0 mean "no measurement".
// base frame: z up, origin on the floor. base_T_cam: optical frame (z forward, x right, y down) in the base frame.
ToteResult estimate_tote(
  const float * depth, int width, int height, const Intrinsics & k, const Eigen::Isometry3d & base_T_cam,
  const ToteParams & p);

// Depth refinement from an initial pose (for example RGB keypoints + PnP). Same checks, but no rival hypotheses.
ToteResult refine_tote(
  const float * depth, int width, int height, const Intrinsics & k, const Eigen::Isometry3d & base_T_cam,
  const Eigen::Isometry3d & init, const ToteParams & p);
}  // namespace wdl

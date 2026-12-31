#include <cmath>
#include <fstream>

#include "wdl_core/docking_core.hpp"

namespace wdl
{
bool MlpPolicy::load(const std::string & path)
{
  layers_.clear();
  std::ifstream f(path);
  std::string magic;
  int version = 0, n = 0;
  if (!(f >> magic >> version >> n) || magic != "wdl_mlp" || version != 1 || n < 1 || n > 8) {return false;}
  std::vector<Layer> in;
  int expect = 4;
  for (int i = 0; i < n; ++i) {
    Layer l{};
    if (!(f >> l.rows >> l.cols) || l.cols != expect || l.rows < 1 || l.rows > 1024) {return false;}
    l.w.resize(static_cast<size_t>(l.rows) * l.cols); l.b.resize(l.rows);
    for (double & v : l.w) {if (!(f >> v) || !std::isfinite(v)) {return false;}}
    for (double & v : l.b) {if (!(f >> v) || !std::isfinite(v)) {return false;}}
    expect = l.rows;
    in.push_back(l);
  }
  if (expect != 2) {return false;}
  layers_ = in;
  return true;
}

Twist2 MlpPolicy::operator()(const Pose2 & g, const Config & c) const
{
  // Fixed scaling, shared with learning/train_bc.py.
  std::vector<double> x{g.x, g.y * 4, std::sin(g.yaw) * 4, std::cos(g.yaw)};
  for (const auto & l : layers_) {
    std::vector<double> y(l.b);
    for (int r = 0; r < l.rows; ++r) {
      for (int k = 0; k < l.cols; ++k) {y[r] += l.w[r * l.cols + k] * x[k];}
      y[r] = std::tanh(y[r]);
    }
    x = y;
  }
  return {x[0] * c.max_v, x[1] * c.max_w};
}
}  // namespace wdl

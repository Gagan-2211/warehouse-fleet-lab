// Offline runner of the exact on-robot estimator. stdin lines: file.f32 width height fx fy cx cy  T(16, row-major) noise dropout seed
// With argument --init each line ends with an initial base_T_tote (16) and only refinement runs.
// stdout per line: file ok confidence coverage fit margin parts points ms  base_T_tote(16)
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>

#include "wdl_perception/tote_pose.hpp"

int main(int argc, char ** argv)
{
  const bool with_init = argc > 1 && std::string(argv[1]) == "--init";
  std::string path; int w, h; wdl::Intrinsics k;
  while (std::cin >> path >> w >> h >> k.fx >> k.fy >> k.cx >> k.cy) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity(); double noise, drop; unsigned seed;
    for (int r = 0; r < 4; ++r) {for (int c = 0; c < 4; ++c) {std::cin >> T.matrix()(r, c);}}
    std::cin >> noise >> drop >> seed;
    Eigen::Isometry3d init = Eigen::Isometry3d::Identity();
    if (with_init) {for (int r = 0; r < 4; ++r) {for (int c = 0; c < 4; ++c) {std::cin >> init.matrix()(r, c);}}}
    std::vector<float> d(static_cast<size_t>(w) * h);
    std::ifstream f(path, std::ios::binary);
    if (!f.read(reinterpret_cast<char *>(d.data()), d.size() * 4)) {std::cerr << "bad file " << path << "\n"; return 1;}
    std::mt19937 g(seed); std::normal_distribution<float> n(0, 1); std::uniform_real_distribution<double> u(0, 1);
    for (float & z : d) {
      if (u(g) < drop) {z = std::numeric_limits<float>::quiet_NaN(); continue;}
      if (z > 0) {z += static_cast<float>(noise * (0.0012 + 0.0019 * (z - 0.4) * (z - 0.4))) * n(g);}
    }
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = with_init ? wdl::refine_tote(d.data(), w, h, k, T, init, wdl::ToteParams()) :
      wdl::estimate_tote(d.data(), w, h, k, T, wdl::ToteParams());
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << path << ' ' << r.ok << ' ' << r.confidence << ' ' << r.coverage << ' ' << r.data_fit << ' ' << r.margin << ' '
              << r.parts << ' ' << r.points << ' ' << ms;
    for (int a = 0; a < 4; ++a) {for (int b = 0; b < 4; ++b) {std::cout << ' ' << r.base_T_tote.matrix()(a, b);}}
    std::cout << "\n";
  }
}

// The numerical part of the MPC law; the problem it solves is written down in laws.hpp.
#include "fleet_control/laws.hpp"

namespace fleet
{
Mpc::Mpc(const Params & p)
: qy_(get(p, "q_y")), qth_(get(p, "q_th")), qv_(get(p, "q_v")), qw_(get(p, "q_w")), ra_(get(p, "r_a")), ral_(get(p, "r_al")), qend_(get(p, "q_end")), max_iter_(int(get(p, "max_iter")))
{
  const Eigen::Matrix<double, N, N> sum = Eigen::Matrix<double, N, N>::Ones().triangularView<Eigen::Lower>();
  A_.setZero(); A_.block<N, N>(0, 0).setIdentity(); A_.block<N, N>(N, N).setIdentity(); A_.block<N, N>(2 * N, 0) = DT * sum; A_.block<N, N>(3 * N, N) = DT * sum;
  reset();
}

int Mpc::solve(const MatZ & H, const VecZ & g, const VecC & l, const VecC & u, VecZ & z, VecC & y) const
{
  const Eigen::LLT<MatZ> chol(H); MatZ J = chol.matrixU().solve(MatZ::Identity()), R = MatZ::Zero(); z = chol.solve(-g); y.setZero(); if (chol.info() != Eigen::Success) {return -1;}
  std::array<int, NZ + 1> row; std::array<double, NZ + 1> side; Eigen::Matrix<double, NZ + 1, 1> lam = Eigen::Matrix<double, NZ + 1, 1>::Zero(); std::array<bool, NC> on{}; int q = 0;      // active limits: row, +1 lower / -1 upper, multiplier
  const auto turn = [](double & a, double & b, double & c, double & s) {      // rotation that turns (a, b) into (h, 0)
      const double h = std::hypot(a, b); c = h > 0 ? a / h : 1; s = h > 0 ? b / h : 0; a = h; b = 0;};
  const auto drop = [&](int k) {
      on[row[k]] = false; for (int i = k; i + 1 < q; ++i) {row[i] = row[i + 1]; side[i] = side[i + 1]; lam[i] = lam[i + 1]; R.col(i) = R.col(i + 1);} lam[q - 1] = lam[q]; row[q - 1] = row[q]; side[q - 1] = side[q]; --q;
      for (int i = k; i < q; ++i) {
        double c, s; turn(R(i, i), R(i + 1, i), c, s); for (int m = i + 1; m < q; ++m) {const double a = R(i, m), b = R(i + 1, m); R(i, m) = c * a + s * b; R(i + 1, m) = c * b - s * a;}
        const VecZ a = J.col(i); J.col(i) = c * a + s * J.col(i + 1); J.col(i + 1) = c * J.col(i + 1) - s * a;
      }};
  for (int it = 0; it < max_iter_; ) {
    const VecC Az = A_ * z; int p = -1; double gap = -1e-8, sign = 0;
    for (int i = 0; i < NC; ++i) {if (!on[i]) {if (Az[i] - l[i] < gap) {gap = Az[i] - l[i]; p = i; sign = 1;} if (u[i] - Az[i] < gap) {gap = u[i] - Az[i]; p = i; sign = -1;}}}
    if (p < 0) {for (int i = 0; i < q; ++i) {y[row[i]] = -side[i] * lam[i];} return it;}
    const VecZ n = sign * A_.row(p).transpose(); row[q] = p; side[q] = sign; lam[q] = 0;
    for (bool added = false; !added; ) {      // move towards the violated limit; limits that get in the way leave the active set
      if (++it > max_iter_) {return -1;}
      VecZ d = J.transpose() * n; const VecZ dz = J.rightCols(NZ - q) * d.tail(NZ - q); Eigen::VectorXd r = R.topLeftCorner(q, q).triangularView<Eigen::Upper>().solve(d.head(q));
      double t1 = 1e300; int k = -1; for (int i = 0; i < q; ++i) {if (r[i] > 1e-12 && lam[i] / r[i] < t1) {t1 = lam[i] / r[i]; k = i;}}
      const double slope = dz.dot(n), t2 = slope > 1e-12 ? -gap / slope : 1e300, t = std::min(t1, t2); if (t > 1e299) {return -1;}
      lam.head(q) -= t * r; lam[q] += t; if (t2 > 1e299) {drop(k); continue;}
      z += t * dz; gap += t * slope; if (t1 < t2) {drop(k); continue;}
      for (int i = NZ - 1; i > q; --i) {double c, s; turn(d[i - 1], d[i], c, s); const VecZ a = J.col(i - 1); J.col(i - 1) = c * a + s * J.col(i); J.col(i) = c * J.col(i) - s * a;}
      R.col(q).setZero(); R.col(q).head(q + 1) = d.head(q + 1); on[p] = true; ++q; added = true;
    }
  }
  return -1;
}

void Mpc::build(const Input & in, const Path & path, MatZ & H, VecZ & g, VecC & l, VecC & u) const
{
  // Predicted places and speeds from the previous plan (or the profile, if there is none), then the condensed problem.
  std::array<double, N + 1> v, kap, ref; double s = in.s, vk = in.v; const auto cap = [&](double q) {return q >= in.stop ? 0.0 : std::min(path.speed(q), std::sqrt(2 * lim_.a_plan * (in.stop - q)));};
  for (int k = 0; k <= N; ++k) {
    v[k] = std::max(vk, .03); kap[k] = path.at(s).kappa; ref[k] = cap(s); s += DT * vk;
    const double free = vk + DT * clamp((ref[k] - vk) / DT, -lim_.a, lim_.a); vk = age_ < 3 && k < N ? clamp(vk + DT * z_[k], 0, std::max(ref[k], 0.0)) : free;
  }
  Eigen::Matrix<double, 4, NZ> S = Eigen::Matrix<double, 4, NZ>::Zero(); Eigen::Vector4d x0(in.ey, in.eth, in.v, in.w); H.setZero(); g.setZero();
  for (int k = 0; k < N; ++k) {
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity(); F(0, 1) = DT * v[k]; F(1, 3) = DT; F(1, 2) = -DT * kap[k]; S = (F * S).eval(); S(2, k) += DT; S(3, N + k) += DT; x0 = F * x0;
    const double e = k == N - 1 ? qend_ : 1; const Eigen::Vector4d q(qy_ * e, qth_ * e, qv_, qw_), d = x0 - Eigen::Vector4d(0, 0, ref[k + 1], kap[k + 1] * ref[k + 1]);
    H.noalias() += S.transpose() * q.asDiagonal() * S; g.noalias() += S.transpose() * q.cwiseProduct(d);
    l[2 * N + k] = -in.v; u[2 * N + k] = std::max(ref[k + 1], in.v - lim_.a * DT * (k + 1) + 1e-6) - in.v;      // never asks for more braking than the base has, so a plan always exists
    l[3 * N + k] = -lim_.w - in.w; u[3 * N + k] = lim_.w - in.w;
  }
  for (int k = 0; k < N; ++k) {H(k, k) += ra_; H(N + k, N + k) += ral_;}
  l.segment<N>(0).setConstant(-lim_.a); u.segment<N>(0).setConstant(lim_.a); l.segment<N>(N).setConstant(-lim_.alpha); u.segment<N>(N).setConstant(lim_.alpha);
}

Output Mpc::step(const Input & in, const Path & path)
{
  MatZ H; VecZ g, z; VecC l, u, y; build(in, path, H, g, l, u); const int it = solve(H, g, l, u, z, y); Output out{0, 0, it < 0 ? max_iter_ : it, 0};
  if (it >= 0 && z.allFinite()) {z_ = z; age_ = 0;} else if (++age_ <= 5) {out.status = 1;} else {out.status = 2; reset(); out.v = 0; out.w = 0; return out;}
  const int k = std::min(N - 1, int(age_ * in.dt / DT)); out.v = clamp(in.v + z_[k] * in.dt, 0, lim_.v); out.w = clamp(in.w + z_[N + k] * in.dt, -lim_.w, lim_.w); return out;
}
}  // namespace fleet

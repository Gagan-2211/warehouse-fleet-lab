// The four laws and the shared driver without ROS or Gazebo.
//   bench check SETTINGS               self-tests with the laws' settings from config/controllers.yaml: exit code 0 = all fine
//   bench qp SETTINGS FILE             random MPC problems with their solutions, for an independent check in Python
//   bench sim LAW k=v,k=v SEED FILE..  drives each path file ("x y yaw" per line, first line "back" for reverse) on a noisy unicycle and prints one line of numbers per file
#include <cstdio>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <random>
#include <sstream>

#include "fleet_control/driver.hpp"

using namespace fleet;

// Reads config/controllers.yaml: "law:" lines followed by indented "name: value" lines, comments ignored.
std::map<std::string, Params> settings(const std::string & file)
{
  std::ifstream f(file); std::map<std::string, Params> out; std::string law; if (!f) {throw std::runtime_error("cannot read " + file);}
  for (std::string ln; std::getline(f, ln); ) {
    ln = ln.substr(0, ln.find('#')); const auto c = ln.find(':'), a = ln.find_first_not_of(' '); if (c == std::string::npos) {continue;} const std::string k = ln.substr(a, c - a);
    if (a == 0) {law = k;} else {out[law][k] = std::stod(ln.substr(c + 1));}
  }
  return out;
}

struct Run {bool done = false; double t = 0, ey2 = 0, eth2 = 0, ey_max = 0, al2 = 0, a2 = 0, end = 0, us = 0, us_max = 0, w_max = 0, v_max = 0, overshoot = 0, far = 0; int n = 0, bad = 0, iters = 0;};

Run simulate(Driver & d, const Path & p, unsigned seed, double noise = 1, double x = 1e9, double y = 0, double yaw = 0, const Driver::Points & seen = {}, double limit = 400, const std::function<void(double)> & event = {})
{
  std::mt19937 rng(seed); std::normal_distribution<double> N(0, 1); Run r; if (x > 1e8) {x = p.x[0]; y = p.y[0]; yaw = p.theta(0) + (p.back ? M_PI : 0);}
  double v = 0, w = 0, bx = 0, by = 0, ba = 0, last_v = d.v(), last_w = 0, s = 0; std::deque<std::pair<double, double>> wire{{0, 0}}; const double dt = 1 / 30.; d.follow(p);
  for (r.t = 0; r.t < limit; r.t += dt) {
    if (int(r.t * 10) != int((r.t - dt) * 10)) {const double k = std::exp(-.01), q = std::sqrt(1 - k * k) * noise; bx = k * bx + q * .012 * N(rng); by = k * by + q * .012 * N(rng); ba = noise * .0033 * N(rng);}      // localisation error as measured in results/baseline/regression_1: 12 mm that drift over about 10 s, 0.19 degrees that jump
    if (event) {event(r.t);}
    const Report o = d.step(x + bx, y + by, yaw + ba, dt, seen); wire.push_back({o.v, o.w}); r.end = std::hypot(x - p.x.back(), y - p.y.back());
    if (std::string(o.mode) == "track") {
      s = p.project(x, y, s - .1, s + .5);      // the base turns 3 % less than told: tyres slip
 const Ref f = p.at(s); const double ey = -std::sin(f.th) * (x - f.x) + std::cos(f.th) * (y - f.y), eth = wrap(yaw - f.th); ++r.n; r.ey2 += ey * ey; r.eth2 += eth * eth; r.ey_max = std::max(r.ey_max, std::abs(ey)); if (std::abs(ey) > .03) {r.far = s;}
      r.al2 += std::pow((o.w - last_w) / dt, 2); r.a2 += std::pow((o.v - last_v) / dt, 2); r.us += o.us; r.us_max = std::max(r.us_max, o.us); r.bad += o.status > 0; r.iters = std::max(r.iters, o.iters);
    }
    r.w_max = std::max(r.w_max, std::abs(o.w)); r.v_max = std::max(r.v_max, std::abs(o.v)); last_v = o.v; last_w = o.w; r.overshoot = std::max(r.overshoot, (x - p.x.back()) * std::cos(p.theta(p.end())) + (y - p.y.back()) * std::sin(p.theta(p.end())));
    if (o.done || o.missed || o.stopped) {r.done = o.done; break;}
    const auto c = wire.front(); wire.pop_front(); for (int i = 0; i < 10; ++i) {const double h = dt / 10, k = h / .05; v += k * (c.first - v); w += k * (.97 * c.second - w); x += h * v * std::cos(yaw); y += h * v * std::sin(yaw); yaw += h * w;}
  }
  r.ey2 = std::sqrt(r.ey2 / std::max(1, r.n)); r.eth2 = std::sqrt(r.eth2 / std::max(1, r.n)); r.al2 = std::sqrt(r.al2 / std::max(1, r.n)); r.a2 = std::sqrt(r.a2 / std::max(1, r.n)); r.us /= std::max(1, r.n); return r;
}

std::vector<std::array<double, 3>> shape(const std::string & kind)      // test tracks: 8 m straight; or 4 m straight, a corner of radius 0.8 m, 4 m straight; or an S-bend of twice 82 degrees and radius 0.28 m, the tightest one of all missions (R06 on its way home)
{
  std::vector<std::array<double, 3>> p; for (int i = 0; i <= (kind == "line" ? 160 : 80); ++i) {p.push_back({i * .05, 0, 0});} if (kind == "line") {return p;}
  if (kind == "bend") {
    double x = 4, y = 0, a = 0; for (int i = 1; i <= 104; ++i) {a += (i <= 32 ? 1 : i <= 64 ? -1 : 0) * .0125 / .28; x += .0125 * std::cos(a); y += .0125 * std::sin(a); p.push_back({x, y, a});} for (int i = 1; i <= 60; ++i) {p.push_back({x + i * .05, y, 0});} return p;
  }
  const double R = .8; for (double a = .06; a < M_PI / 2; a += .06) {p.push_back({4 + R * std::sin(a), R * (1 - std::cos(a)), a});} for (int i = 0; i <= 80; ++i) {p.push_back({4 + R, R + i * .05, M_PI / 2});} return p;
}

constexpr double RECOVER = 3;      // m: back to within 3 cm by then after starting 15 cm beside the path. A condition for every setting that scripts/tune.py may choose
int failed = 0;
void check(bool ok, const std::string & what) {std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str()); failed += !ok;}
std::string num(double v) {char b[40]; std::snprintf(b, sizeof b, "%.4g", v); return b;}

Mpc::VecZ random_qp(const Mpc & m, std::mt19937 & rng, const Path & p, Mpc::MatZ & H, Mpc::VecZ & g, Mpc::VecC & l, Mpc::VecC & u, Mpc::VecC & y, int & it)
{
  std::uniform_real_distribution<double> U(-1, 1); const double s = p.end() * (U(rng) + 1) / 2; Input in{0, 0, 0, s, .15 * U(rng), .4 * U(rng), .3 + .3 * U(rng), .8 * U(rng), 0, U(rng) > .5 ? s + .4 : p.end(), 1 / 30.};
  Mpc::VecZ z = Mpc::VecZ::Zero(); y.setZero(); m.build(in, p, H, g, l, u); it = m.solve(H, g, l, u, z, y); return z;
}

int self_test(const std::map<std::string, Params> & SET)
{
  const Limits lim; const Path corner(shape("corner"), false, lim), bend(shape("bend"), false, lim), line(shape("line"), false, lim);
  for (double v : {.1, .25, .6}) {      // 1. LQR gain: the Riccati equation holds, and for a short period the gain approaches the textbook solution of the continuous problem
    double res; const auto K = Lqr::gain(v, 1 / 30., 8, 2, 1, &res), F = Lqr::gain(v, 1e-3, 8, 2, 1); const double k1 = std::sqrt(8.), k2 = std::sqrt(2 + 2 * v * k1); 
    check(res < 1e-9 && std::abs(F[0] / k1 - 1) < .01 && std::abs(F[1] / k2 - 1) < .01 && K[0] * v > 0 && K[1] > 0, "LQR gain at " + num(v) + " m/s: K = [" + num(K[0]) + ", " + num(K[1]) + "], Riccati residual " + num(res) + ", continuous solution [" + num(k1) + ", " + num(k2) + "], closed loop stable");
  }
  Mpc m(SET.at("mpc")); std::mt19937 rng(1); double worst = 0, over = 0; int lost = 0; std::vector<int> its;      // 2. MPC solver: optimality conditions on random problems
  for (int i = 0; i < 2000; ++i) {
    Mpc::MatZ H; Mpc::VecZ g; Mpc::VecC l, u, y; int it; const auto z = random_qp(m, rng, corner, H, g, l, u, y, it); if (it < 0) {++lost; continue;}
    const Mpc::VecC Az = m.constraints() * z; over = std::max({over, (Az - u).maxCoeff(), (l - Az).maxCoeff()}); worst = std::max(worst, (H * z + g + m.constraints().transpose() * y).lpNorm<Eigen::Infinity>() / std::max(1.0, g.lpNorm<Eigen::Infinity>())); its.push_back(it);
  }
  std::sort(its.begin(), its.end()); check(lost == 0 && over < 1e-6 && worst < 1e-6, "MPC solver on 2000 random problems: " + std::to_string(lost) + " unsolved, limits exceeded by at most " + num(over) + ", gradient residual at most " + num(worst) + ", iterations " + std::to_string(its[its.size() / 2]) + " in the middle case, " + std::to_string(its[its.size() * 99 / 100]) + " in 99 of 100, at most " + std::to_string(its.back()));
  std::map<std::string, std::vector<double>> first;
  for (const auto & [name, par] : SET) {
    Driver d(make_law(name, par)); d.follow(line); std::vector<double> cmd; for (int i = 0; i < 45; ++i) {const auto o = d.step(.5 + i * .01, .08, .05, 1 / 30., {}); cmd.push_back(o.w);} first[name] = cmd;
    Driver a(make_law(name, par)), b(make_law(name, par)), c(make_law(name, par)), e(make_law(name, par)), f(make_law(name, par)), h(make_law(name, par));
    const Run off = simulate(a, line, 1, 0, 0, .15, 0), turn = simulate(b, corner, 1, 0), noisy = simulate(c, corner, 2, 1);      // 3. starts 15 cm beside the path; clean corner; corner with localisation error
    check(off.done && off.end < .03 && off.overshoot < .02 && off.far < RECOVER, name + ": from 15 cm beside the path back to within 3 cm after " + num(off.far) + " m, ends " + num(off.end * 100) + " cm from the goal");
    check(turn.done && turn.ey_max < .10 && noisy.done && turn.w_max <= lim.w && turn.v_max <= lim.v + 1e-9, name + ": 0.8 m corner, largest lateral error " + num(turn.ey_max * 100) + " cm, " + num(turn.t) + " s; with localisation error " + num(noisy.ey_max * 100) + " cm; solver problems " + std::to_string(turn.bad + noisy.bad));
    const Run snake = simulate(h, bend, 1, 0); check(snake.done && snake.ey_max < (name == "lqr" || name == "mpc" ? .05 : .10), name + ": S-bend of radius 0.28 m, largest lateral error " + num(snake.ey_max * 100) + " cm");
    Driver::Points box; for (double q = -.3; q <= .3; q += .03) {box.push_back({3.0, q});} Run stop = simulate(e, line, 1, 0, 0, 0, 0, box, 12);      // 4. an obstacle on the path
    check(!stop.done && stop.end > 8 - 3 + .45 && stop.end < 8 - 3 + .75, name + ": stops " + num(stop.end - 5) + " m before a box on the path (centre to surface)");
    const Run halt = simulate(f, line, 1, 0, 0, 0, 0, {}, 60, [&](double t) {if (t >= 4) {f.halt();}}); check(!halt.done && halt.t - 4 < 1.6 && halt.t > 4, name + ": halt from " + num(halt.v_max) + " m/s takes " + num(halt.t - 4) + " s");
  }
  for (auto i = first.begin(); i != first.end(); ++i) {for (auto j = std::next(i); j != first.end(); ++j) {double d = 0; for (size_t k = 0; k < i->second.size(); ++k) {d = std::max(d, std::abs(i->second[k] - j->second[k]));} check(d > .01, i->first + " and " + j->first + " answer the same situation differently (up to " + num(d) + " rad/s)");}}      // 5. really four laws
  auto own = std::make_unique<Mpc>(SET.at("mpc")); Mpc * solver = own.get(); Driver bad(std::move(own)); double at = 0;      // 6. the solver fails from 6.5 s on, on the way to the corner at full speed
  const Run r = simulate(bad, corner, 1, 0, 1e9, 0, 0, {}, 12, [&](double t) {if (t >= 6.5) {solver->cut(0);} if (bad.v() > 0) {at = t;}});
  check(!r.done && r.bad > 5 && r.v_max > .55 && at > 6.5 && at < 8.2 && r.ey_max < .10, "MPC whose solver stops working at full speed: " + std::to_string(r.bad) + " failures reported, robot at rest after " + num(at - 6.5) + " s, largest lateral error " + num(r.ey_max * 100) + " cm");
  std::vector<std::array<double, 3>> rev; for (int i = 0; i <= 26; ++i) {rev.push_back({0, i * .05, -M_PI / 2});} Driver g(make_law("lqr", SET.at("lqr"))); const Run back = simulate(g, Path(rev, true, lim), 3, 1);      // 7. reversing out of a bay
  check(back.done && back.end < .06 && back.v_max <= lim.v_back + 1e-9, "reverse 1.3 m out of a bay: ends " + num(back.end * 100) + " cm from the goal at up to " + num(back.v_max) + " m/s");
  const float inf = INFINITY; const std::vector<float> beams{.225f, 3, 3, .225f, inf, .30f, .31f, 2, .9f, 2, .22f};
  std::string kept; for (size_t i = 0; i < beams.size(); ++i) {kept += fleet::lone(beams, i) ? '-' : '+';}
  check(kept == "-++-++++++-", "lidar: a lone beam nearer than 0.35 m is dropped, two together, or a lone one further away, are kept: " + kept);
  std::printf("%s\n", failed ? "SELF-TEST FAILED" : "all self-tests passed"); return failed > 0;
}

int main(int argc, char ** argv)
{
  const std::string what = argc > 1 ? argv[1] : ""; if (what == "check" && argc == 3) {return self_test(settings(argv[2]));}
  if (what == "qp" && argc == 4) {
    std::ofstream f(argv[3]); f.precision(17); Mpc m(settings(argv[2]).at("mpc")); std::mt19937 rng(7); const Path p(shape("corner"), false, Limits());
    for (int i = 0; i < 40; ++i) {Mpc::MatZ H; Mpc::VecZ g; Mpc::VecC l, u, y; int it; const auto z = random_qp(m, rng, p, H, g, l, u, y, it); for (int a = 0; a < H.rows(); ++a) {for (int b = 0; b < H.cols(); ++b) {f << H(a, b) << ' ';}} f << g.transpose() << ' ' << l.transpose() << ' ' << u.transpose() << ' ' << z.transpose() << ' ' << it << '\n';}
    return 0;
  }
  if (what != "sim" || argc < 6) {std::cerr << "usage: bench check SETTINGS | qp SETTINGS FILE | sim LAW k=v,... SEED FILE..\n"; return 2;}
  Params par; std::stringstream list(argv[3]); for (std::string kv; std::getline(list, kv, ','); ) {const auto e = kv.find('='); if (e != std::string::npos) {par[kv.substr(0, e)] = std::stod(kv.substr(e + 1));}}
  Driver aside(make_law(argv[2], par)); const Run off = simulate(aside, Path(shape("line"), false, Limits()), 1, 0, 0, .15, 0);
  for (int i = 5; i < argc; ++i) {
    std::ifstream f(argv[i]); std::vector<std::array<double, 3>> p; bool back = false; for (std::string ln; std::getline(f, ln); ) {if (ln == "back") {back = true; continue;} std::array<double, 3> q; std::stringstream(ln) >> q[0] >> q[1] >> q[2]; p.push_back(q);}
    Driver d(make_law(argv[2], par)); const unsigned seed = std::stoi(argv[4]) + i; std::mt19937 rng(seed + 999); std::normal_distribution<double> N(0, 1); const Path q(p, back, d.lim); const double a = q.theta(0) + (back ? M_PI : 0), o = .02 * N(rng);      // starts a little beside the path, as after reversing and turning
    const Run r = simulate(d, q, seed, 1, q.x[0] - o * std::sin(a), q.y[0] + o * std::cos(a), a + .03 * N(rng)); std::printf("%d %.2f %.5f %.5f %.5f %.4f %.4f %.4f %.1f %.1f %d %d %.2f\n", r.done, r.t, r.ey2, r.eth2, r.ey_max, r.al2, r.a2, r.end, r.us, r.us_max, r.bad, r.iters, off.far);
  }
}

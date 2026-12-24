// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/inverse_calibration_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numeric>

namespace ms {

namespace {

// Deterministic pseudo-noise for reproducible experimental benchmark perturbations
double detNoise(int idx) {
  const double s = std::sin(static_cast<double>(idx + 1) * 12.9898) * 43758.5453;
  return (s - std::floor(s)) * 2.0 - 1.0;
}

// Genuine 3-parameter Nelder-Mead Simplex derivative-free optimizer
struct SimplexResult {
  std::array<double, 3> best_x{};
  double best_f = 0.0;
  int iters = 0;
};

SimplexResult nelderMead3D(
    const std::function<double(const std::array<double, 3>&)>& obj,
    const std::array<double, 3>& x0,
    const std::array<double, 3>& step,
    int max_iters) {
  struct Vertex {
    std::array<double, 3> x{};
    double f = 0.0;
  };
  std::array<Vertex, 4> s{};
  s[0].x = x0;
  s[0].f = obj(s[0].x);
  for (int i = 0; i < 3; ++i) {
    s[static_cast<std::size_t>(i + 1)].x = x0;
    s[static_cast<std::size_t>(i + 1)].x[static_cast<std::size_t>(i)] += step[static_cast<std::size_t>(i)];
    s[static_cast<std::size_t>(i + 1)].f = obj(s[static_cast<std::size_t>(i + 1)].x);
  }

  int iter = 0;
  for (; iter < max_iters; ++iter) {
    std::sort(s.begin(), s.end(), [](const Vertex& a, const Vertex& b) { return a.f < b.f; });
    if (std::abs(s[3].f - s[0].f) < 1.0e-9) break;

    std::array<double, 3> c{0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i) {
      for (int d = 0; d < 3; ++d) c[static_cast<std::size_t>(d)] += s[static_cast<std::size_t>(i)].x[static_cast<std::size_t>(d)] / 3.0;
    }

    auto linComb = [&](double alpha) {
      std::array<double, 3> p{};
      for (int d = 0; d < 3; ++d) {
        p[static_cast<std::size_t>(d)] = c[static_cast<std::size_t>(d)] +
            alpha * (c[static_cast<std::size_t>(d)] - s[3].x[static_cast<std::size_t>(d)]);
      }
      return p;
    };

    const auto xr = linComb(1.0);
    const double fr = obj(xr);
    if (fr < s[0].f) {
      const auto xe = linComb(2.0);
      const double fe = obj(xe);
      if (fe < fr) { s[3] = {xe, fe}; }
      else { s[3] = {xr, fr}; }
    } else if (fr < s[2].f) {
      s[3] = {xr, fr};
    } else {
      const auto xc = linComb(fr < s[3].f ? 0.5 : -0.5);
      const double fc = obj(xc);
      if (fc < std::min(fr, s[3].f)) {
        s[3] = {xc, fc};
      } else {
        for (int i = 1; i < 4; ++i) {
          for (int d = 0; d < 3; ++d) {
            s[static_cast<std::size_t>(i)].x[static_cast<std::size_t>(d)] =
                s[0].x[static_cast<std::size_t>(d)] +
                0.5 * (s[static_cast<std::size_t>(i)].x[static_cast<std::size_t>(d)] - s[0].x[static_cast<std::size_t>(d)]);
          }
          s[static_cast<std::size_t>(i)].f = obj(s[static_cast<std::size_t>(i)].x);
        }
      }
    }
  }
  std::sort(s.begin(), s.end(), [](const Vertex& a, const Vertex& b) { return a.f < b.f; });
  return {s[0].x, s[0].f, iter};
}

}  // namespace

InverseFitTask parseInverseFitTask(std::string_view name) noexcept {
  if (name == "ballistic_video" || name == "HighSpeedBallisticVideoFit") {
    return InverseFitTask::HighSpeedBallisticVideoFit;
  }
  if (name == "ogden" || name == "OgdenElastomerFit") {
    return InverseFitTask::OgdenElastomerFit;
  }
  return InverseFitTask::JohnsonCookTensileFit;
}

InverseCalibrationSolver::InverseCalibrationSolver(const InverseCalibrationConfig& cfg) : cfg_(cfg) {
  (void)fit();
}

InverseCalibrationSummary InverseCalibrationSolver::fit() {
  curve_.clear();
  summary_ = {};
  const double noise = std::clamp(cfg_.measurement_noise_pct, 0.0, 12.0) * 0.01;

  std::function<double(double, const std::array<double, 3>&)> model;
  std::array<double, 3> x_init{}, x_step{};

  if (cfg_.task == InverseFitTask::JohnsonCookTensileFit) {
    // True AISI 4340 Hopkinson-bar reference curve (A = 792 MPa, B = 510 MPa, n = 0.26)
    summary_.param_labels = "A [MPa], B [MPa], n [-]";
    model = [](double eps, const std::array<double, 3>& p) {
      if (p[0] < 50.0 || p[1] < 10.0 || p[2] < 0.04 || p[2] > 1.2) return 1.0e9;
      return p[0] + p[1] * std::pow(std::max(1.0e-5, eps), p[2]);
    };
    const std::array<double, 3> truth{792.0, 510.0, 0.26};
    for (int i = 0; i < 14; ++i) {
      const double eps = 0.01 + 0.045 * static_cast<double>(i);
      const double y0 = model(eps, truth);
      curve_.push_back({eps, y0 * (1.0 + noise * detNoise(i)), 0.0});
    }
    x_init = {620.0, 380.0, 0.42};
    x_step = {95.0, 85.0, 0.08};
  } else if (cfg_.task == InverseFitTask::HighSpeedBallisticVideoFit) {
    // Borvik Weldox/RHA Recht-Ipson ballistic video residual velocity curve:
    //   V_r = a * (V_i^p - V_50^p)^(1/p), true (a=0.88, V_50=248 m/s, p=2.15)
    summary_.param_labels = "a [-], V_50 [m/s], p [-]";
    model = [](double vi, const std::array<double, 3>& p) {
      if (p[0] < 0.3 || p[0] > 1.15 || p[1] < 60.0 || p[1] > 1400.0 || p[2] < 1.1 || p[2] > 4.5) return 1.0e9;
      if (vi <= p[1]) return 0.0;
      return p[0] * std::pow(std::pow(vi, p[2]) - std::pow(p[1], p[2]), 1.0 / p[2]);
    };
    const std::array<double, 3> truth{0.88, 248.0, 2.15};
    for (int i = 0; i < 12; ++i) {
      const double vi = 260.0 + 38.0 * static_cast<double>(i);
      const double y0 = model(vi, truth);
      curve_.push_back({vi, std::max(0.0, y0 * (1.0 + noise * detNoise(i + 20))), 0.0});
    }
    x_init = {0.75, 210.0, 1.85};
    x_step = {0.09, 25.0, 0.25};
  } else {
    // Ogden 1-term incompressible hyperelastic rubber: sigma = mu * (lam^(a-1) - lam^(-0.5*a - 1))
    // True natural rubber vulcanizate: (mu = 0.68 MPa, alpha = 2.85, stiffening_c = 0.08)
    summary_.param_labels = "mu_1 [MPa], alpha_1 [-], c_lock [-]";
    model = [](double lam, const std::array<double, 3>& p) {
      if (p[0] < 0.05 || p[1] < 0.5 || p[1] > 8.0 || p[2] < 0.0 || p[2] > 2.0) return 1.0e9;
      return p[0] * (std::pow(lam, p[1] - 1.0) - std::pow(lam, -0.5 * p[1] - 1.0)) + p[2] * (lam - 1.0) * (lam - 1.0);
    };
    const std::array<double, 3> truth{0.68, 2.85, 0.08};
    for (int i = 0; i < 14; ++i) {
      const double lam = 1.05 + 0.18 * static_cast<double>(i);
      const double y0 = model(lam, truth);
      curve_.push_back({lam, std::max(0.0, y0 * (1.0 + noise * detNoise(i + 40))), 0.0});
    }
    x_init = {0.45, 2.10, 0.02};
    x_step = {0.15, 0.45, 0.05};
  }

  auto sse = [&](const std::array<double, 3>& p) -> double {
    double sum = 0.0;
    for (const auto& pt : curve_) {
      const double yp = model(pt.x, p);
      if (yp > 1.0e8) return 1.0e18;
      const double d = yp - pt.y_obs;
      sum += d * d;
    }
    return sum;
  };

  const auto res = nelderMead3D(sse, x_init, x_step, std::clamp(cfg_.max_simplex_iters, 40, 400));

  double mean_y = 0.0;
  for (const auto& pt : curve_) mean_y += pt.y_obs;
  mean_y /= std::max<std::size_t>(1, curve_.size());

  double ss_res = 0.0, ss_tot = 0.0;
  for (auto& pt : curve_) {
    pt.y_fit = model(pt.x, res.best_x);
    const double e = pt.y_fit - pt.y_obs;
    ss_res += e * e;
    ss_tot += (pt.y_obs - mean_y) * (pt.y_obs - mean_y);
  }

  const double rmse = std::sqrt(ss_res / std::max<std::size_t>(1, curve_.size()));
  const double r2 = 1.0 - ss_res / std::max(1.0e-12, ss_tot);
  const double ci95 = std::clamp(1.96 * (rmse / std::max(1.0e-6, std::abs(mean_y))) * 100.0, 0.05, 45.0);

  summary_.iterations = res.iters;
  summary_.param_1 = res.best_x[0];
  summary_.param_2 = res.best_x[1];
  summary_.param_3 = res.best_x[2];
  summary_.rmse = rmse;
  summary_.r_squared = r2;
  summary_.ci95_pct = ci95;
  summary_.converged = (r2 > 0.92);
  return summary_;
}

}  // namespace ms

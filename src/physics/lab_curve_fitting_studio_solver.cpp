// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/lab_curve_fitting_studio_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
bool solve3x3(const double A[3][3], const double b[3], double x[3]) {
  double M[3][4]{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) M[i][j] = A[i][j];
    M[i][3] = b[i];
  }
  for (int c = 0; c < 3; ++c) {
    int piv = c;
    for (int r = c + 1; r < 3; ++r) {
      if (std::abs(M[r][c]) > std::abs(M[piv][c])) piv = r;
    }
    if (std::abs(M[piv][c]) < 1e-18) return false;
    if (piv != c) {
      for (int k = 0; k < 4; ++k) std::swap(M[c][k], M[piv][k]);
    }
    const double d = M[c][c];
    for (int k = c; k < 4; ++k) M[c][k] /= d;
    for (int r = 0; r < 3; ++r) {
      if (r == c) continue;
      const double f = M[r][c];
      for (int k = c; k < 4; ++k) M[r][k] -= f * M[c][k];
    }
  }
  x[0] = M[0][3]; x[1] = M[1][3]; x[2] = M[2][3];
  return true;
}
}  // namespace

FittingConstitutiveModel parseFittingModel(std::string_view name) noexcept {
  if (name == "ogden" || name == "rubber") return FittingConstitutiveModel::OgdenHyperelastic;
  if (name == "hgo" || name == "bio") return FittingConstitutiveModel::HgoBioTissue;
  if (name == "prony" || name == "dma") return FittingConstitutiveModel::PronyViscoelastic;
  if (name == "jh2" || name == "ceramic") return FittingConstitutiveModel::JohnsonHolmquistJh2;
  return FittingConstitutiveModel::JohnsonCookPlastic;
}

LabCurveFittingStudioSolver::LabCurveFittingStudioSolver(const LabCurveFittingConfig& cfg) : cfg_(cfg) {
  generateBuiltinLabDataset();
  (void)fitLevenbergMarquardt();
}

double LabCurveFittingStudioSolver::evalModel(double x, const std::array<double, 3>& p) const noexcept {
  if (cfg_.model == FittingConstitutiveModel::JohnsonCookPlastic) {
    const double eps = std::max(1e-5, x);
    return p[0] + p[1] * std::pow(eps, std::clamp(p[2], 0.03, 1.5));
  }
  if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    const double lam = std::max(1.001, x);
    const double a = std::clamp(p[1], 0.4, 8.0);
    return p[0] * (std::pow(lam, a - 1.0) - std::pow(lam, -0.5 * a - 1.0)) + p[2] * (lam - 1.0);
  }
  if (cfg_.model == FittingConstitutiveModel::HgoBioTissue) {
    const double lam = std::max(1.001, x);
    const double i4m1 = std::max(0.0, lam * lam - 1.0);
    return 2.0 * p[0] * (lam - 1.0 / (lam * lam)) + p[1] * i4m1 * std::exp(std::clamp(p[2], 0.05, 8.0) * i4m1 * i4m1);
  }
  if (cfg_.model == FittingConstitutiveModel::PronyViscoelastic) {
    const double t = std::max(0.0, x);
    return p[0] + p[1] * std::exp(-t / std::max(0.02, p[2]));
  }
  // Johnson-Holmquist JH-2 intact strength envelope
  const double ps = std::max(0.01, x);
  return p[0] * std::pow(ps + std::clamp(p[2], 0.01, 0.5), std::clamp(p[1], 0.1, 1.2));
}

void LabCurveFittingStudioSolver::generateBuiltinLabDataset() {
  pts_.clear();
  const double noise = std::clamp(cfg_.noise_pct, 0.0, 15.0) * 0.01;
  std::array<double, 3> truth{792.0, 510.0, 0.26};
  double x_lo = 0.01, x_hi = 0.45;
  if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    truth = {1.45, 2.35, 0.18}; x_lo = 1.05; x_hi = 3.20;
  } else if (cfg_.model == FittingConstitutiveModel::HgoBioTissue) {
    truth = {18.5, 42.0, 1.85}; x_lo = 1.02; x_hi = 1.48;
  } else if (cfg_.model == FittingConstitutiveModel::PronyViscoelastic) {
    truth = {120.0, 380.0, 1.65}; x_lo = 0.0; x_hi = 6.0;
  } else if (cfg_.model == FittingConstitutiveModel::JohnsonHolmquistJh2) {
    truth = {0.93, 0.60, 0.08}; x_lo = 0.05; x_hi = 2.50;
  }
  constexpr int N = 18;
  for (int i = 0; i < N; ++i) {
    const double x = x_lo + (x_hi - x_lo) * static_cast<double>(i) / static_cast<double>(N - 1);
    const double y0 = evalModel(x, truth);
    const double det_noise = noise * std::sin(static_cast<double>(i) * 2.17 + 0.4) * 0.65;
    pts_.push_back({x, y0 * (1.0 + det_noise), 0.0});
  }
}

int LabCurveFittingStudioSolver::loadExperimentalCsv(std::string_view csv_text) {
  std::vector<LabDataPoint> parsed;
  std::istringstream iss{std::string(csv_text)};
  std::string line;
  while (std::getline(iss, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::replace(line.begin(), line.end(), ';', ' ');
    std::istringstream ls(line);
    double x = 0.0, y = 0.0;
    if (ls >> x >> y) {
      parsed.push_back({x, y, 0.0});
    }
  }
  if (parsed.size() >= 4) {
    pts_ = std::move(parsed);
    (void)fitLevenbergMarquardt();
    return static_cast<int>(pts_.size());
  }
  return 0;
}

LabCurveFittingResult LabCurveFittingStudioSolver::fitLevenbergMarquardt() {
  res_ = {};
  if (cfg_.model == FittingConstitutiveModel::JohnsonCookPlastic) {
    res_.model_name = "Johnson-Cook Plasticity";
    res_.param_names = {"A_MPa", "B_MPa", "n"};
  } else if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    res_.model_name = "Ogden Hyperelastic";
    res_.param_names = {"mu1_MPa", "alpha1", "c_lin"};
  } else if (cfg_.model == FittingConstitutiveModel::HgoBioTissue) {
    res_.model_name = "Holzapfel-Gasser-Ogden (HGO)";
    res_.param_names = {"c10_kPa", "k1_kPa", "k2"};
  } else if (cfg_.model == FittingConstitutiveModel::PronyViscoelastic) {
    res_.model_name = "Prony Viscoelastic Series";
    res_.param_names = {"G_inf_MPa", "G1_MPa", "tau1_s"};
  } else {
    res_.model_name = "Johnson-Holmquist JH-2 Ceramic";
    res_.param_names = {"A", "N", "T_star"};
  }

  std::array<double, 3> p{450.0, 320.0, 0.35};
  std::array<double, 3> p_lo{10.0, 10.0, 0.04};
  std::array<double, 3> p_hi{3000.0, 3000.0, 1.40};
  if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    p = {1.0, 2.0, 0.1}; p_lo = {0.05, 0.5, 0.0}; p_hi = {40.0, 7.5, 10.0};
  } else if (cfg_.model == FittingConstitutiveModel::HgoBioTissue) {
    p = {12.0, 25.0, 1.2}; p_lo = {0.5, 0.5, 0.1}; p_hi = {500.0, 2000.0, 7.5};
  } else if (cfg_.model == FittingConstitutiveModel::PronyViscoelastic) {
    p = {80.0, 250.0, 1.0}; p_lo = {1.0, 1.0, 0.05}; p_hi = {5000.0, 5000.0, 100.0};
  } else if (cfg_.model == FittingConstitutiveModel::JohnsonHolmquistJh2) {
    p = {0.75, 0.50, 0.05}; p_lo = {0.1, 0.1, 0.01}; p_hi = {2.5, 1.15, 0.45};
  }

  auto sse = [&](const std::array<double, 3>& cand) {
    double s = 0.0;
    for (const auto& pt : pts_) {
      const double r = pt.y_exp - evalModel(pt.x, cand);
      s += r * r;
    }
    return s;
  };

  double lambda = 1e-2;
  double cur_cost = sse(p);
  int iters = 0;
  for (int it = 1; it <= cfg_.max_lm_iters; ++it) {
    iters = it;
    double JtJ[3][3]{};
    double Jtr[3]{};
    for (const auto& pt : pts_) {
      const double f0 = evalModel(pt.x, p);
      const double r = pt.y_exp - f0;
      double J[3]{};
      for (int k = 0; k < 3; ++k) {
        std::array<double, 3> p_eps = p;
        const double h = std::max(1e-5, std::abs(p[k]) * 1e-4);
        p_eps[k] += h;
        J[k] = (evalModel(pt.x, p_eps) - f0) / h;
      }
      for (int a = 0; a < 3; ++a) {
        Jtr[a] += J[a] * r;
        for (int b = 0; b < 3; ++b) JtJ[a][b] += J[a] * J[b];
      }
    }
    double A[3][3]{};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) A[a][b] = JtJ[a][b];
      A[a][a] += lambda * std::max(1e-6, JtJ[a][a]);
    }
    double dp[3]{};
    if (!solve3x3(A, Jtr, dp)) {
      lambda *= 10.0;
      continue;
    }
    std::array<double, 3> cand = p;
    double step_norm = 0.0;
    for (int k = 0; k < 3; ++k) {
      cand[k] = std::clamp(p[k] + dp[k], p_lo[k], p_hi[k]);
      step_norm += std::abs(cand[k] - p[k]) / std::max(1e-4, std::abs(p[k]));
    }
    const double cand_cost = sse(cand);
    if (cand_cost < cur_cost) {
      p = cand;
      cur_cost = cand_cost;
      lambda = std::max(1e-7, lambda * 0.35);
      if (step_norm < 1e-6) break;
    } else {
      lambda = std::min(1e6, lambda * 5.0);
    }
  }

  double mean_y = 0.0;
  for (auto& pt : pts_) {
    pt.y_model = evalModel(pt.x, p);
    mean_y += pt.y_exp;
  }
  mean_y /= static_cast<double>(std::max<std::size_t>(1, pts_.size()));
  double ss_tot = 0.0, ss_res = 0.0;
  for (const auto& pt : pts_) {
    ss_tot += (pt.y_exp - mean_y) * (pt.y_exp - mean_y);
    ss_res += (pt.y_exp - pt.y_model) * (pt.y_exp - pt.y_model);
  }
  res_.params = p;
  res_.data_points = static_cast<int>(pts_.size());
  res_.lm_iterations = iters;
  res_.rmse = std::sqrt(ss_res / static_cast<double>(std::max<std::size_t>(1, pts_.size())));
  res_.r_squared = 1.0 - ss_res / std::max(1e-12, ss_tot);
  res_.ci95_pct = std::clamp(1.96 * (res_.rmse / std::max(1e-6, std::abs(mean_y))) * 100.0, 0.05, 25.0);
  res_.converged = (res_.r_squared > 0.90);
  res_.status = res_.converged ? "LM_CONVERGED_HIGH_R2" : "LM_LOW_R2_CHECK_MODEL";
  return res_;
}

std::string LabCurveFittingStudioSolver::exportLsDynaCard() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4);
  o << "$# LS-DYNA Keyword Card generated by Material Simulator 8.0 Levenberg-Marquardt Studio\n";
  if (cfg_.model == FittingConstitutiveModel::JohnsonCookPlastic) {
    o << "*MAT_JOHNSON_COOK\n"
      << "$#     mid        ro         g         e        pr\n"
      << "         1   7.85e-9   79400.0  205000.0      0.29\n"
      << "$#       a         b         n         c         m        tm        tr\n"
      << "  " << res_.params[0] << "  " << res_.params[1] << "    " << res_.params[2] << "    0.0140    1.0300   1793.00    293.15\n";
  } else if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    o << "*MAT_OGDEN_RUBBER\n"
      << "$#     mid        ro        pr       mu1    alpha1\n"
      << "         1   1.15e-9     0.495  " << res_.params[0] << "  " << res_.params[1] << "\n";
  } else {
    o << "*MAT_JH2_CERAMIC\n"
      << "$#     mid         a         n     tstar\n"
      << "         1  " << res_.params[0] << "  " << res_.params[1] << "  " << res_.params[2] << "\n";
  }
  return o.str();
}

std::string LabCurveFittingStudioSolver::exportAbaqusCard() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4);
  o << "** Abaqus Input Deck Card generated by Material Simulator 8.0\n"
    << "*MATERIAL, NAME=" << cfg_.material_label << "\n";
  if (cfg_.model == FittingConstitutiveModel::JohnsonCookPlastic) {
    o << "*PLASTIC, HARDENING=JOHNSON COOK\n"
      << res_.params[0] << ", " << res_.params[1] << ", " << res_.params[2] << ", 1.03, 1793.0, 293.15\n";
  } else if (cfg_.model == FittingConstitutiveModel::OgdenHyperelastic) {
    o << "*HYPERELASTIC, OGDEN, N=1\n"
      << res_.params[0] << ", " << res_.params[1] << ", 0.002\n";
  } else {
    o << "** Fitted Parameters: " << res_.param_names[0] << "=" << res_.params[0]
      << ", " << res_.param_names[1] << "=" << res_.params[1]
      << ", " << res_.param_names[2] << "=" << res_.params[2] << "\n";
  }
  return o.str();
}

std::string LabCurveFittingStudioSolver::exportMaterialJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << "{\"material\":\"" << cfg_.material_label
    << "\",\"model\":\"" << res_.model_name
    << "\",\"" << res_.param_names[0] << "\":" << res_.params[0]
    << ",\"" << res_.param_names[1] << "\":" << res_.params[1]
    << ",\"" << res_.param_names[2] << "\":" << res_.params[2]
    << ",\"r2\":" << res_.r_squared << ",\"rmse\":" << res_.rmse << "}";
  return o.str();
}

std::string LabCurveFittingStudioSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << "{\"model\":\"" << res_.model_name
    << "\",\"p0\":" << res_.params[0]
    << ",\"p1\":" << res_.params[1]
    << ",\"p2\":" << res_.params[2]
    << ",\"r2\":" << res_.r_squared
    << ",\"rmse\":" << res_.rmse
    << ",\"ci95\":" << res_.ci95_pct
    << ",\"iters\":" << res_.lm_iterations
    << ",\"status\":\"" << res_.status << "\"}";
  return o.str();
}

}  // namespace ms

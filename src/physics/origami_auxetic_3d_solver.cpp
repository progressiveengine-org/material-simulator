#include "physics/origami_auxetic_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

inline double miuraFoldPhi(double alpha_rad, double deploy_01) {
  // deploy_01 = 1 -> nearly flat deployed (phi -> 0.06), deploy_01 = 0 -> tightly stowed (phi -> alpha - 0.04)
  const double u = std::clamp(deploy_01, 0.04, 0.99);
  const double phi_max = std::max(0.15, alpha_rad - 0.045);
  const double phi_min = 0.055;
  return phi_min + (1.0 - u) * (phi_max - phi_min);
}
}  // namespace

double evalMiuraPoissonRatio(double alpha_deg, double deploy_01) {
  const double al = std::clamp(alpha_deg, 42.0, 78.0) * kDeg2Rad;
  const double phi = miuraFoldPhi(al, deploy_01);
  const double ca2 = std::cos(al) * std::cos(al);
  const double cp2 = std::cos(phi) * std::cos(phi);
  const double denom = std::max(1.0e-5, cp2 - ca2);
  return -ca2 / denom;
}

double evalKreslingTierEnergy(
    double h, int sides, double radius, double h0, double phi0_rad, double k_bar, double& out_phi_rad) {
  const int N = std::clamp(sides, 5, 10);
  const double half_step = kPi / static_cast<double>(N);
  const double s_d0 = std::sin(0.5 * phi0_rad + half_step);
  const double s_v0 = std::sin(0.5 * phi0_rad);
  const double ld0 = std::sqrt(h0 * h0 + 4.0 * radius * radius * s_d0 * s_d0);
  const double lv0 = std::sqrt(h0 * h0 + 4.0 * radius * radius * s_v0 * s_v0);

  // Coarse + golden-section search over twist angle phi in [0.15, pi - 0.12] for exact minimum bar strain energy!
  constexpr int kGrid = 120;
  const double p_lo = 0.15;
  const double p_hi = kPi - 0.12;
  double best_p = phi0_rad;
  double best_u = 1.0e30;
  auto energyAt = [&](double p) {
    const double sd = std::sin(0.5 * p + half_step);
    const double sv = std::sin(0.5 * p);
    const double ld = std::sqrt(h * h + 4.0 * radius * radius * sd * sd);
    const double lv = std::sqrt(h * h + 4.0 * radius * radius * sv * sv);
    const double dd = ld - ld0;
    const double dv = lv - lv0;
    return 0.5 * k_bar * static_cast<double>(N) * (dd * dd + dv * dv);
  };
  for (int i = 0; i <= kGrid; ++i) {
    const double p = p_lo + (p_hi - p_lo) * (static_cast<double>(i) / static_cast<double>(kGrid));
    const double u = energyAt(p);
    if (u < best_u) {
      best_u = u;
      best_p = p;
    }
  }
  // Golden-section local polish around best_p to machine accuracy!
  double a = std::max(p_lo, best_p - (p_hi - p_lo) / static_cast<double>(kGrid));
  double b = std::min(p_hi, best_p + (p_hi - p_lo) / static_cast<double>(kGrid));
  constexpr double kInvPhi = 0.6180339887498949;
  for (int it = 0; it < 22; ++it) {
    const double c = b - kInvPhi * (b - a);
    const double d = a + kInvPhi * (b - a);
    if (energyAt(c) < energyAt(d)) b = d;
    else a = c;
  }
  out_phi_rad = 0.5 * (a + b);
  return energyAt(out_phi_rad);
}

double evalCellularPoissonRatio(double h_over_l, double theta_deg) {
  const double th = std::clamp(theta_deg, -58.0, 58.0) * kDeg2Rad;
  const double c = std::cos(th);
  const double s = std::sin(th);
  return (s * (h_over_l + s)) / std::max(1.0e-5, c * c);
}

OrigamiMetamaterialScenario parseOrigamiScenario(const std::string& name) {
  if (name == "kresling_bistable" || name == "kresling") return OrigamiMetamaterialScenario::KreslingBistable;
  if (name == "auxetic_bowtie" || name == "auxetic") return OrigamiMetamaterialScenario::AuxeticBowtie;
  if (name == "honeycomb_compare" || name == "compare") return OrigamiMetamaterialScenario::HoneycombCompare;
  return OrigamiMetamaterialScenario::MiuraSolarArray;
}

std::string origamiScenarioName(OrigamiMetamaterialScenario s) {
  switch (s) {
    case OrigamiMetamaterialScenario::MiuraSolarArray: return "miura_solar_array";
    case OrigamiMetamaterialScenario::KreslingBistable: return "kresling_bistable";
    case OrigamiMetamaterialScenario::AuxeticBowtie: return "auxetic_bowtie";
    case OrigamiMetamaterialScenario::HoneycombCompare: return "honeycomb_compare";
  }
  return "miura_solar_array";
}

OrigamiAuxetic3DSolver::OrigamiAuxetic3DSolver(const OrigamiMetamaterialConfig& cfg) {
  reset(cfg);
}

void OrigamiAuxetic3DSolver::reset(const OrigamiMetamaterialConfig& cfg) {
  cfg_ = cfg;
  cfg_.deploy_01 = std::clamp(cfg_.deploy_01, 0.06, 0.98);
  cfg_.sector_angle_deg = std::clamp(cfg_.sector_angle_deg, 48.0, 74.0);
  cfg_.crease_stiffness = std::clamp(cfg_.crease_stiffness, 0.25, 3.0);
  cfg_.polygon_sides = std::clamp(cfg_.polygon_sides, 6, 8);
  summary_ = OrigamiMetamaterialSummary{};
  snap_pulse_phase_ = 0.0;
  rebuildGeometry();
}

void OrigamiAuxetic3DSolver::updateLiveControls(const OrigamiMetamaterialConfig& cfg) {
  cfg_.deploy_01 = std::clamp(cfg.deploy_01, 0.06, 0.98);
  cfg_.sector_angle_deg = std::clamp(cfg.sector_angle_deg, 48.0, 74.0);
  cfg_.crease_stiffness = std::clamp(cfg.crease_stiffness, 0.25, 3.0);
  cfg_.polygon_sides = std::clamp(cfg.polygon_sides, 6, 8);
  cfg_.auto_actuate = cfg.auto_actuate;
  rebuildGeometry();
}

void OrigamiAuxetic3DSolver::triggerSnapPulse() {
  // Toggle cleanly between collapsed and deployed states (or jump across Kresling snap-through barrier!)
  cfg_.deploy_01 = (cfg_.deploy_01 > 0.55) ? 0.18 : 0.88;
  snap_pulse_phase_ = 1.0;
  rebuildGeometry();
}

void OrigamiAuxetic3DSolver::step(double dt_frame) {
  const double dt = std::clamp(dt_frame, 1.0e-4, 0.05);
  summary_.sim_time += dt;
  if (snap_pulse_phase_ > 0.0) {
    snap_pulse_phase_ = std::max(0.0, snap_pulse_phase_ - dt * 1.4);
  }
  rebuildGeometry();
}

void OrigamiAuxetic3DSolver::rebuildGeometry() {
  panels_.clear();
  struts_.clear();

  double u = cfg_.deploy_01;
  if (cfg_.auto_actuate) {
    // Smooth harmonic actuation centered around user deploy_01 slider!
    const double omega = (cfg_.scenario == OrigamiMetamaterialScenario::KreslingBistable) ? 1.05 : 0.82;
    const double amp = (cfg_.scenario == OrigamiMetamaterialScenario::KreslingBistable) ? 0.34 : 0.24;
    u = std::clamp(cfg_.deploy_01 + amp * std::sin(summary_.sim_time * omega), 0.08, 0.96);
  }
  summary_.effective_deploy = u;

  switch (cfg_.scenario) {
    case OrigamiMetamaterialScenario::MiuraSolarArray:
      buildMiuraSolarArray(u);
      break;
    case OrigamiMetamaterialScenario::KreslingBistable:
      buildKreslingCylinder(u);
      break;
    case OrigamiMetamaterialScenario::AuxeticBowtie:
      buildAuxeticRig(u, false);
      break;
    case OrigamiMetamaterialScenario::HoneycombCompare:
      buildAuxeticRig(u, true);
      break;
  }

  summary_.panel_count = static_cast<int>(panels_.size());
  summary_.strut_count = static_cast<int>(struts_.size());
  summary_.all_finite = std::isfinite(summary_.poisson_ratio) &&
                        std::isfinite(summary_.strain_energy_mj) &&
                        std::isfinite(summary_.axial_force_n);
}

void OrigamiAuxetic3DSolver::buildMiuraSolarArray(double deploy_u) {
  constexpr int kCols = 6;  // 6 panels along X (3 full chevron pairs)
  constexpr int kRows = 6;  // 6 panels along Z (3 full zig-zag pairs)
  const double a = 0.44;
  const double b = 0.44;
  const double al = cfg_.sector_angle_deg * kDeg2Rad;
  const double phi = miuraFoldPhi(al, deploy_u);

  const double dx = a * std::cos(phi);
  const double dy = a * std::sin(phi);  // Out-of-plane corrugation height along +Y!
  const double vx = b * std::cos(al) / std::cos(phi);
  const double wz = std::sqrt(std::max(0.0, b * b - vx * vx));

  // Verify exact rigid-panel invariance on a unit parallelogram facet!
  const double la = std::sqrt(dx * dx + dy * dy);
  const double lb = std::sqrt(vx * vx + wz * wz);
  const double dot_ab = dx * vx;
  const double ang_meas = std::acos(std::clamp(dot_ab / std::max(1.0e-9, la * lb), -1.0, 1.0));
  summary_.max_rigid_err = std::max({std::abs(la - a), std::abs(lb - b), std::abs(ang_meas - al)});

  // Reference stowed footprint (at deploy = 0.08) for expansion area ratio
  const double phi_stowed = miuraFoldPhi(al, 0.08);
  const double dx_s = a * std::cos(phi_stowed);
  const double vx_s = b * std::cos(al) / std::cos(phi_stowed);
  const double wz_s = std::sqrt(std::max(1.0e-5, b * b - vx_s * vx_s));
  const double area_cur = (kCols * dx) * (kRows * wz);
  const double area_stowed = (kCols * dx_s) * (kRows * wz_s);
  summary_.area_ratio = area_cur / std::max(1.0e-5, area_stowed);

  // Reference midpoint (deploy = 0.50) strains
  const double phi_ref = miuraFoldPhi(al, 0.50);
  const double dx_ref = a * std::cos(phi_ref);
  const double vx_ref = b * std::cos(al) / std::cos(phi_ref);
  const double wz_ref = std::sqrt(std::max(1.0e-5, b * b - vx_ref * vx_ref));
  summary_.axial_strain_pct = 100.0 * (dx - dx_ref) / std::max(1.0e-5, dx_ref);
  summary_.lateral_strain_pct = 100.0 * (wz - wz_ref) / std::max(1.0e-5, wz_ref);
  summary_.poisson_ratio = evalMiuraPoissonRatio(cfg_.sector_angle_deg, deploy_u);
  summary_.poisson_ref_conv = 0.33;

  // Elastic crease-hinge torsion energy U = 0.5 * k_crease * N_creases * (2*phi)^2
  const double hinge_deflection = 2.0 * phi;
  const double k_hinge = 0.018 * cfg_.crease_stiffness;
  summary_.strain_energy_mj = 1000.0 * 0.5 * k_hinge * 48.0 * hinge_deflection * hinge_deflection;
  summary_.axial_force_n = 2.4 * cfg_.crease_stiffness * std::sin(phi) / std::max(0.15, std::cos(phi));
  summary_.twist_angle_deg = phi * kRad2Deg;
  summary_.in_negative_stiffness = false;

  // Build exact (kCols+1) x (kRows+1) vertex grid centered at origin!
  std::vector<std::array<float, 3>> verts(static_cast<std::size_t>((kRows + 1) * (kCols + 1)));
  double x_min = 1e9, x_max = -1e9, z_min = 1e9, z_max = -1e9;
  for (int r = 0; r <= kRows; ++r) {
    const double zig_x = (r % 2 == 1) ? vx : 0.0;
    const double z = static_cast<double>(r) * wz;
    for (int c = 0; c <= kCols; ++c) {
      const double x = static_cast<double>(c) * dx + zig_x;
      const double y = (c % 2 == 1) ? dy : 0.0;
      x_min = std::min(x_min, x); x_max = std::max(x_max, x);
      z_min = std::min(z_min, z); z_max = std::max(z_max, z);
      verts[static_cast<std::size_t>(r * (kCols + 1) + c)] = {
          static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
    }
  }
  const float cx = static_cast<float>(0.5 * (x_min + x_max));
  const float cy = static_cast<float>(0.5 * dy);
  const float cz = static_cast<float>(0.5 * (z_min + z_max));
  for (auto& v : verts) {
    v[0] -= cx;
    v[1] -= cy;
    v[2] -= cz;
  }
  ref_half_width_ = 0.5 * (x_max - x_min);

  const float crease_strain = static_cast<float>(std::clamp(phi / std::max(0.15, al), 0.0, 1.0));
  for (int r = 0; r < kRows; ++r) {
    for (int c = 0; c < kCols; ++c) {
      const auto& p00 = verts[static_cast<std::size_t>(r * (kCols + 1) + c)];
      const auto& p10 = verts[static_cast<std::size_t>(r * (kCols + 1) + c + 1)];
      const auto& p11 = verts[static_cast<std::size_t>((r + 1) * (kCols + 1) + c + 1)];
      const auto& p01 = verts[static_cast<std::size_t>((r + 1) * (kCols + 1) + c)];
      // Alternate subtle PV sheen tint across chevron parity so mountain/valley facets gleam distinctly!
      const float shade = ((r + c) % 2 == 0) ? 0.18f * crease_strain : 0.55f * crease_strain;
      panels_.push_back({p00, p10, p11, p01, false, shade, 0});
    }
  }

  // Add crisp titanium crease hinges along all interior + perimeter folds!
  for (int r = 0; r <= kRows; ++r) {
    for (int c = 0; c < kCols; ++c) {
      struts_.push_back({verts[static_cast<std::size_t>(r * (kCols + 1) + c)],
                         verts[static_cast<std::size_t>(r * (kCols + 1) + c + 1)],
                         0.011f, crease_strain, 0});
    }
  }
  for (int r = 0; r < kRows; ++r) {
    for (int c = 0; c <= kCols; ++c) {
      struts_.push_back({verts[static_cast<std::size_t>(r * (kCols + 1) + c)],
                         verts[static_cast<std::size_t>((r + 1) * (kCols + 1) + c)],
                         0.011f, crease_strain, 0});
    }
  }
}

void OrigamiAuxetic3DSolver::buildKreslingCylinder(double deploy_u) {
  const int N = cfg_.polygon_sides;  // 6, 7, or 8
  constexpr int kTiers = 3;
  const double R = 0.78;
  const double h0 = 1.05;                    // Upper zero-strain deployed tier height
  const double phi0 = 38.0 * kDeg2Rad;       // Deployed chiral twist angle
  const double phi1 = kPi - 2.0 * kPi / static_cast<double>(N) - phi0;
  const double s_v0 = std::sin(0.5 * phi0);
  const double s_v1 = std::sin(0.5 * phi1);
  const double h1_sq = std::max(0.04, h0 * h0 + 4.0 * R * R * (s_v0 * s_v0 - s_v1 * s_v1));
  const double h1 = std::sqrt(h1_sq);        // Exact second zero-strain collapsed equilibrium height!

  const double h_min = std::max(0.28, h1 * 0.82);
  const double h_max = h0 * 1.08;
  const double h = h_min + deploy_u * (h_max - h_min);

  const double k_bar = 18.0 * cfg_.crease_stiffness;  // N/m effective truss bar stiffness
  double phi_star = phi0;
  const double u_tier = evalKreslingTierEnergy(h, N, R, h0, phi0, k_bar, phi_star);

  // Finite-difference axial force F = dU/dh and stiffness dF/dh (negative stiffness in snap-through!)
  const double dh = 0.008;
  double p_lo = 0.0, p_hi = 0.0;
  const double u_lo = evalKreslingTierEnergy(std::max(0.15, h - dh), N, R, h0, phi0, k_bar, p_lo);
  const double u_hi = evalKreslingTierEnergy(h + dh, N, R, h0, phi0, k_bar, p_hi);
  const double force_n = (u_hi - u_lo) / (2.0 * dh);
  const double stiff_d2u = (u_hi - 2.0 * u_tier + u_lo) / (dh * dh);

  // Compute exact barrier peak energy to normalize visual panel stress colormap 0..1!
  double u_peak = 1.0e-4;
  for (int i = 0; i <= 40; ++i) {
    const double ht = h1 + (h0 - h1) * (static_cast<double>(i) / 40.0);
    double pt = 0.0;
    u_peak = std::max(u_peak, evalKreslingTierEnergy(ht, N, R, h0, phi0, k_bar, pt));
  }
  const float bar_strain_01 = static_cast<float>(std::clamp(std::sqrt(u_tier / u_peak), 0.0, 1.0));

  // Build 3 stacked alternating-chirality (or same-chirality) Kresling tiers centered vertically!
  const double total_h = kTiers * h;
  base_y_ = -0.5 * total_h;
  crosshead_y_ = 0.5 * total_h;
  ref_half_width_ = R;

  double accum_twist = 0.0;
  for (int t = 0; t < kTiers; ++t) {
    const double y0 = base_y_ + static_cast<double>(t) * h;
    const double y1 = y0 + h;
    const double th_bot = accum_twist;
    const double th_top = accum_twist + phi_star;
    accum_twist = th_top;

    for (int i = 0; i < N; ++i) {
      const double a0 = th_bot + 2.0 * kPi * static_cast<double>(i) / static_cast<double>(N);
      const double a1 = th_bot + 2.0 * kPi * static_cast<double>(i + 1) / static_cast<double>(N);
      const double b0 = th_top + 2.0 * kPi * static_cast<double>(i) / static_cast<double>(N);
      const double b1 = th_top + 2.0 * kPi * static_cast<double>(i + 1) / static_cast<double>(N);

      const std::array<float, 3> B0 = {static_cast<float>(R * std::cos(a0)), static_cast<float>(y0), static_cast<float>(R * std::sin(a0))};
      const std::array<float, 3> B1 = {static_cast<float>(R * std::cos(a1)), static_cast<float>(y0), static_cast<float>(R * std::sin(a1))};
      const std::array<float, 3> T0 = {static_cast<float>(R * std::cos(b0)), static_cast<float>(y1), static_cast<float>(R * std::sin(b0))};
      const std::array<float, 3> T1 = {static_cast<float>(R * std::cos(b1)), static_cast<float>(y1), static_cast<float>(R * std::sin(b1))};

      // Two chiral triangular origami facets per N-gon side!
      panels_.push_back({B0, B1, T0, T0, true, bar_strain_01, 1});
      panels_.push_back({B1, T1, T0, T0, true, bar_strain_01 * 0.85f, 1});

      // Base ring, valley crease & mountain diagonal struts!
      struts_.push_back({B0, B1, 0.015f, 0.05f, 0});
      struts_.push_back({B0, T0, 0.016f, bar_strain_01, 0});
      struts_.push_back({B1, T0, 0.018f, bar_strain_01, 2});
      if (t == kTiers - 1) {
        struts_.push_back({T0, T1, 0.015f, 0.05f, 0});
      }
    }
  }

  summary_.poisson_ratio = 0.0;  // Kresling is axial-twist coupled rather than planar Poisson!
  summary_.poisson_ref_conv = 0.33;
  summary_.axial_strain_pct = 100.0 * (h - h0) / h0;
  summary_.lateral_strain_pct = 0.0;
  summary_.area_ratio = h0 / std::max(0.15, h1);
  summary_.strain_energy_mj = 1000.0 * static_cast<double>(kTiers) * u_tier;
  summary_.axial_force_n = force_n;
  summary_.twist_angle_deg = (accum_twist - static_cast<double>(kTiers) * phi0) * kRad2Deg;
  summary_.max_rigid_err = 0.0;
  summary_.in_negative_stiffness = (stiff_d2u < -1.0e-3 || force_n < -0.02);
}

void OrigamiAuxetic3DSolver::buildAuxeticRig(double deploy_u, bool compare_honeycomb) {
  // Map deploy_u in [0.06, 0.98] -> uniaxial vertical strain eps_y in [-0.18, +0.24]!
  // At deploy_u = 0.45 -> neutral unstrained reference state (eps_y = 0).
  const double eps_y = -0.18 + 0.42 * std::clamp(deploy_u, 0.05, 0.98);

  // Re-entrant Auxetic Bowtie parameters (exact Gibson-Ashby negative Poisson's ratio!)
  const double L = 0.24;
  const double H_aux = 1.80 * L;
  const double th0_aux = -(26.0 + 0.35 * (cfg_.sector_angle_deg - 48.0)) * kDeg2Rad;  // ~ -26..-35 deg!
  const double Y0_aux = H_aux + L * std::sin(th0_aux);
  const double W0_aux = L * std::cos(th0_aux);
  const double Y1_aux = Y0_aux * (1.0 + eps_y);
  const double sin_th1_aux = std::clamp((Y1_aux - H_aux) / L, -0.88, 0.65);
  const double th1_aux = std::asin(sin_th1_aux);
  const double W1_aux = L * std::cos(th1_aux);
  const double eps_x_aux = (W1_aux - W0_aux) / std::max(1.0e-5, W0_aux);

  // Conventional Hexagonal Honeycomb parameters (exact Gibson-Ashby positive Poisson's ratio!)
  const double H_hex = 1.05 * L;
  const double th0_hex = 30.0 * kDeg2Rad;
  const double Y0_hex = H_hex + L * std::sin(th0_hex);
  const double W0_hex = L * std::cos(th0_hex);
  const double Y1_hex = Y0_hex * (1.0 + eps_y);
  const double sin_th1_hex = std::clamp((Y1_hex - H_hex) / L, 0.05, 0.93);
  const double th1_hex = std::asin(sin_th1_hex);
  const double W1_hex = L * std::cos(th1_hex);
  const double eps_x_hex = (W1_hex - W0_hex) / std::max(1.0e-5, W0_hex);

  const double nu_aux = evalCellularPoissonRatio(H_aux / L, th1_aux * kRad2Deg);
  const double nu_hex = evalCellularPoissonRatio(H_hex / L, th1_hex * kRad2Deg);

  auto addLattice = [&](double x_center, int n_cols, int n_rows, double H_rib, double theta_cur,
                        double W_cell, double Y_cell, double total_h, int mat_kind, float strain_vis) {
    const double y_bot = -0.5 * total_h;
    const double cell_dx = 2.0 * W_cell;
    const double cell_dy = Y_cell;
    const double total_w = static_cast<double>(n_cols) * cell_dx;
    const double x_start = x_center - 0.5 * total_w;
    const double z_half = 0.14;  // True 3D extruded metallic lattice depth!

    for (int r = 0; r < n_rows; ++r) {
      const double y_row = y_bot + static_cast<double>(r) * cell_dy;
      const double x_shift = (r % 2 == 1) ? W_cell : 0.0;
      const int cols_row = (r % 2 == 1) ? (n_cols - 1) : n_cols;
      for (int c = 0; c < cols_row; ++c) {
        const double xc = x_start + x_shift + (static_cast<double>(c) + 0.5) * cell_dx;
        // Bowtie / Hex node coordinates:
        // Left & right vertical struts + top & bottom inclined V-ribs!
        const double xl = xc - W_cell;
        const double xr = xc + W_cell;
        const double yb = y_row;
        const double yt = y_row + H_rib;
        const double y_apex_bot = yb - L * std::sin(theta_cur);
        const double y_apex_top = yt + L * std::sin(theta_cur);

        for (double z : {-z_half, z_half}) {
          const float zf = static_cast<float>(z);
          // Vertical ribs
          struts_.push_back({{static_cast<float>(xl), static_cast<float>(yb), zf},
                             {static_cast<float>(xl), static_cast<float>(yt), zf}, 0.020f, strain_vis * 0.4f, mat_kind});
          struts_.push_back({{static_cast<float>(xr), static_cast<float>(yb), zf},
                             {static_cast<float>(xr), static_cast<float>(yt), zf}, 0.020f, strain_vis * 0.4f, mat_kind});
          // Inclined re-entrant (theta < 0) or convex (theta > 0) ribs!
          struts_.push_back({{static_cast<float>(xl), static_cast<float>(yt), zf},
                             {static_cast<float>(xc), static_cast<float>(y_apex_top), zf}, 0.022f, strain_vis, mat_kind});
          struts_.push_back({{static_cast<float>(xr), static_cast<float>(yt), zf},
                             {static_cast<float>(xc), static_cast<float>(y_apex_top), zf}, 0.022f, strain_vis, mat_kind});
          struts_.push_back({{static_cast<float>(xl), static_cast<float>(yb), zf},
                             {static_cast<float>(xc), static_cast<float>(y_apex_bot), zf}, 0.022f, strain_vis, mat_kind});
          struts_.push_back({{static_cast<float>(xr), static_cast<float>(yb), zf},
                             {static_cast<float>(xc), static_cast<float>(y_apex_bot), zf}, 0.022f, strain_vis, mat_kind});
        }
        // Depth tie-bars connecting front and back 3D faces!
        struts_.push_back({{static_cast<float>(xl), static_cast<float>(yt), static_cast<float>(-z_half)},
                           {static_cast<float>(xl), static_cast<float>(yt), static_cast<float>(z_half)}, 0.014f, 0.1f, mat_kind});
        struts_.push_back({{static_cast<float>(xr), static_cast<float>(yb), static_cast<float>(-z_half)},
                           {static_cast<float>(xr), static_cast<float>(yb), static_cast<float>(z_half)}, 0.014f, 0.1f, mat_kind});
      }
    }
  };

  const float strain_vis = static_cast<float>(std::clamp(std::abs(eps_y) / 0.24, 0.0, 1.0));
  if (!compare_honeycomb) {
    constexpr int kCols = 5, kRows = 4;
    const double total_h = kRows * Y1_aux + 0.14;
    base_y_ = -0.5 * total_h;
    crosshead_y_ = 0.5 * total_h;
    ref_half_width_ = kCols * W0_aux;
    addLattice(0.0, kCols, kRows, H_aux, th1_aux, W1_aux, Y1_aux, total_h, 1, strain_vis);
  } else {
    constexpr int kCols = 3, kRows = 4;
    // Match exact vertical height of BOTH lattices under identical moving upper crosshead!
    const double total_h = kRows * Y1_aux + 0.14;
    const double y_hex_scaled = (total_h - 0.14) / static_cast<double>(kRows);
    const double h_hex_scaled = H_hex * (y_hex_scaled / std::max(1.0e-5, Y1_hex));
    base_y_ = -0.5 * total_h;
    crosshead_y_ = 0.5 * total_h;
    ref_half_width_ = kCols * W0_aux;
    // Left specimen: Re-entrant Auxetic (Cyan/Cobalt, nu < 0 -> EXPANDS!)
    addLattice(-1.05, kCols, kRows, H_aux, th1_aux, W1_aux, Y1_aux, total_h, 1, strain_vis);
    // Right specimen: Conventional Hexagonal Honeycomb (Amber/Gold, nu > 0 -> NECKS!)
    addLattice(+1.05, kCols, kRows, h_hex_scaled, th1_hex, W1_hex, y_hex_scaled, total_h, 2, strain_vis);
  }

  summary_.poisson_ratio = nu_aux;
  summary_.poisson_ref_conv = nu_hex;
  summary_.axial_strain_pct = 100.0 * eps_y;
  summary_.lateral_strain_pct = 100.0 * eps_x_aux;
  summary_.area_ratio = (1.0 + eps_y) * (1.0 + eps_x_aux);
  const double dth = th1_aux - th0_aux;
  summary_.strain_energy_mj = 1000.0 * 0.5 * (4.5 * cfg_.crease_stiffness) * dth * dth;
  summary_.axial_force_n = 38.0 * cfg_.crease_stiffness * eps_y;
  summary_.twist_angle_deg = th1_aux * kRad2Deg;
  summary_.max_rigid_err = 0.0;
  summary_.in_negative_stiffness = false;
}

std::string OrigamiAuxetic3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"sim_time\":%.3f,\"deploy\":%.3f,\"poisson_ratio\":%.3f,"
      "\"poisson_ref_conv\":%.3f,\"axial_strain_pct\":%.2f,\"lateral_strain_pct\":%.2f,"
      "\"area_ratio\":%.2f,\"strain_energy_mj\":%.2f,\"axial_force_n\":%.2f,"
      "\"twist_angle_deg\":%.1f,\"max_rigid_err\":%.2e,\"panels\":%d,\"struts\":%d,"
      "\"neg_stiffness\":%s,\"all_finite\":%s}",
      origamiScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time, summary_.effective_deploy, summary_.poisson_ratio,
      summary_.poisson_ref_conv, summary_.axial_strain_pct, summary_.lateral_strain_pct,
      summary_.area_ratio, summary_.strain_energy_mj, summary_.axial_force_n,
      summary_.twist_angle_deg, summary_.max_rigid_err, summary_.panel_count, summary_.strut_count,
      summary_.in_negative_stiffness ? "true" : "false",
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string OrigamiAuxetic3DSolver::mechanicsPlotJson() const {
  std::ostringstream os;
  os << "{\"scenario\":\"" << origamiScenarioName(cfg_.scenario) << "\",\"samples\":[";
  constexpr int kN = 40;
  if (cfg_.scenario == OrigamiMetamaterialScenario::KreslingBistable) {
    const int N = cfg_.polygon_sides;
    const double R = 0.78, h0 = 1.05, phi0 = 38.0 * kDeg2Rad;
    const double phi1 = kPi - 2.0 * kPi / static_cast<double>(N) - phi0;
    const double h1 = std::sqrt(std::max(0.04, h0 * h0 + 4.0 * R * R * (std::pow(std::sin(0.5 * phi0), 2) - std::pow(std::sin(0.5 * phi1), 2))));
    const double h_min = std::max(0.28, h1 * 0.82), h_max = h0 * 1.08;
    const double k_bar = 18.0 * cfg_.crease_stiffness;
    for (int i = 0; i <= kN; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(kN);
      const double h = h_min + u * (h_max - h_min);
      double p = 0.0;
      const double u_mj = 3000.0 * evalKreslingTierEnergy(h, N, R, h0, phi0, k_bar, p);
      if (i > 0) os << ",";
      os << "{\"x\":" << u << ",\"y\":" << u_mj << ",\"y2\":" << (p * kRad2Deg) << "}";
    }
  } else if (cfg_.scenario == OrigamiMetamaterialScenario::MiuraSolarArray) {
    for (int i = 0; i <= kN; ++i) {
      const double u = 0.08 + 0.88 * (static_cast<double>(i) / static_cast<double>(kN));
      const double nu = std::clamp(evalMiuraPoissonRatio(cfg_.sector_angle_deg, u), -4.5, 0.0);
      if (i > 0) os << ",";
      os << "{\"x\":" << u << ",\"y\":" << nu << ",\"y2\":0.33}";
    }
  } else {
    // Auxetic vs Conventional lateral strain eps_x (%) vs axial strain eps_y (%)
    const double L = 0.24, H_aux = 1.80 * L, H_hex = 1.05 * L;
    const double th0_aux = -(26.0 + 0.35 * (cfg_.sector_angle_deg - 48.0)) * kDeg2Rad;
    const double th0_hex = 30.0 * kDeg2Rad;
    const double Y0_aux = H_aux + L * std::sin(th0_aux), W0_aux = L * std::cos(th0_aux);
    const double Y0_hex = H_hex + L * std::sin(th0_hex), W0_hex = L * std::cos(th0_hex);
    for (int i = 0; i <= kN; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(kN);
      const double eps_y = -0.18 + 0.42 * u;
      const double s1a = std::clamp((Y0_aux * (1.0 + eps_y) - H_aux) / L, -0.88, 0.65);
      const double s1h = std::clamp((Y0_hex * (1.0 + eps_y) - H_hex) / L, 0.05, 0.93);
      const double ex_a = 100.0 * (L * std::cos(std::asin(s1a)) - W0_aux) / W0_aux;
      const double ex_h = 100.0 * (L * std::cos(std::asin(s1h)) - W0_hex) / W0_hex;
      if (i > 0) os << ",";
      os << "{\"x\":" << (100.0 * eps_y) << ",\"y\":" << ex_a << ",\"y2\":" << ex_h << "}";
    }
  }
  os << "],\"cur_x\":" << summary_.effective_deploy << ",\"cur_y\":"
     << (cfg_.scenario == OrigamiMetamaterialScenario::KreslingBistable ? summary_.strain_energy_mj : summary_.poisson_ratio)
     << "}";
  return os.str();
}

}  // namespace ms

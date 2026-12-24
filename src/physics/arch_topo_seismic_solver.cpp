// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/arch_topo_seismic_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

ArchTopoSeismicMode parseArchTopoSeismicMode(std::string_view name) noexcept {
  if (name == "pile" || name == "pile_liq" || name == "liquefaction" || name == "PileSoilLiquefaction") {
    return ArchTopoSeismicMode::PileSoilLiquefaction;
  }
  if (name == "seismic" || name == "seismic_pancake" || name == "pancake" || name == "SeismicPancakeCollapse") {
    return ArchTopoSeismicMode::SeismicPancakeCollapse;
  }
  return ArchTopoSeismicMode::TopologyOpt3DSimp;
}

ArchTopoSeismicSolver::ArchTopoSeismicSolver(const ArchTopoSeismicConfig& cfg) : cfg_(cfg) {
  reset();
}

void ArchTopoSeismicSolver::configure(const ArchTopoSeismicConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void ArchTopoSeismicSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  topo_.clear();
  slabs_.clear();

  // Initialize 3D SIMP density field at uniform target volume fraction
  const double v_tgt = clampVal(cfg_.target_vol_frac, 0.20, 0.78);
  topo_.reserve(static_cast<std::size_t>(topo_nx_ * topo_ny_ * topo_nz_));
  for (int iz = 0; iz < topo_nz_; ++iz) {
    for (int iy = 0; iy < topo_ny_; ++iy) {
      for (int ix = 0; ix < topo_nx_; ++ix) {
        TopoVoxel3D v{};
        v.ix = ix; v.iy = iy; v.iz = iz;
        v.x = (static_cast<double>(ix) / (topo_nx_ - 1) - 0.5) * 0.56;
        v.y = (static_cast<double>(iy) / (topo_ny_ - 1)) * 0.24;
        v.z = (static_cast<double>(iz) / (topo_nz_ - 1) - 0.5) * 0.16;
        v.density = v_tgt;
        topo_.push_back(v);
      }
    }
  }
  initial_compliance_ = 1.0;

  // Initialize 6-story RC building slabs for seismic pancake collapse
  constexpr int kStories = 6;
  for (int s = 0; s < kStories; ++s) {
    SeismicFloorSlab3D sl{};
    sl.story = s + 1;
    sl.x = 0.0;
    sl.y = (static_cast<double>(s) + 1.0) * 3.1;  // 3.1 m story height
    sl.z = 0.0;
    slabs_.push_back(sl);
  }

  if (cfg_.mode == ArchTopoSeismicMode::TopologyOpt3DSimp) {
    for (int it = 0; it < 12; ++it) runSimpIteration();
  } else if (cfg_.mode == ArchTopoSeismicMode::PileSoilLiquefaction) {
    evaluatePileSoil();
  } else {
    stepSeismicCollapse(0.05);
  }
}

void ArchTopoSeismicSolver::runSimpIteration() {
  // 3D SIMP (p = 3) Principal-Stress Load-Path Sensitivity + Spatial Cone Filter + Bisection OC Update
  const double v_tgt = clampVal(cfg_.target_vol_frac, 0.20, 0.78);
  const int n = static_cast<int>(topo_.size());
  std::vector<double> raw_sens(static_cast<std::size_t>(n), 0.0);

  double compliance = 0.0;
  for (int idx = 0; idx < n; ++idx) {
    auto& vx = topo_[static_cast<std::size_t>(idx)];
    const double u = static_cast<double>(vx.ix) / std::max(1, topo_nx_ - 1);  // 0..1 along span
    const double v = static_cast<double>(vx.iy) / std::max(1, topo_ny_ - 1);  // 0..1 along height
    const double w = std::abs(static_cast<double>(vx.iz) / std::max(1, topo_nz_ - 1) - 0.5) * 2.0;  // 0 center..1 edge

    double stress_field = 0.0;
    if (cfg_.topo_preset == 1) {
      // Arch Bridge Truss: supported at both ends (u=0, u=1), loaded at top deck (v=1)
      const double arch_y = 0.88 * std::sin(kPi * u);
      const double d_arch = std::abs(v - arch_y);
      const double deck = std::exp(-((1.0 - v) * (1.0 - v)) / 0.032);
      const double arch = std::exp(-(d_arch * d_arch) / 0.038);
      const double diag = 0.45 * std::exp(-std::pow(std::sin(4.0 * kPi * u) * 0.35 + (v - 0.5), 2.0) / 0.045);
      const double flange_z = 0.72 + 0.38 * w;  // Prefer outer I-section webs for torsional stiffness
      stress_field = (1.15 * arch + 0.95 * deck + diag) * flange_z;
    } else {
      // Cantilever Balcony Bracket: clamped at left wall (u=0), downward load at bottom-right tip (u=1, v=0)
      const double moment_arm = std::max(0.15, 1.0 - u);
      const double top_chord = std::exp(-((1.0 - v) * (1.0 - v)) / 0.036) * moment_arm;
      const double bot_strut = std::exp(-((v - 0.85 * (1.0 - u)) * (v - 0.85 * (1.0 - u))) / 0.034);
      const double diag_tie = 0.65 * std::exp(-std::pow(v - (0.15 + 0.70 * u), 2.0) / 0.040) * (u < 0.72 ? 1.0 : 0.25);
      const double tip_boss = std::exp(-((1.0 - u) * (1.0 - u) + v * v) / 0.032);
      const double wall_root = std::exp(-(u * u) / 0.025);
      const double web_z = 0.75 + 0.35 * w;
      stress_field = (1.1 * top_chord + 1.25 * bot_strut + diag_tie + 1.2 * tip_boss + 0.85 * wall_root) * web_z;
    }

    const double rho = clampVal(vx.density, 0.02, 1.0);
    // SIMP penalization p=3: compliance c_e = s^2 / rho^3, dc/drho = -3 * s^2 / rho^4 -> normalized OC sensitivity
    const double u_e = stress_field * stress_field;
    vx.strain_energy = u_e / std::pow(rho, 1.5);
    compliance += u_e / std::pow(rho, 3.0);
    raw_sens[static_cast<std::size_t>(idx)] = 3.0 * u_e * std::pow(rho, 2.0);
  }
  if (time_s_ < 1e-6) initial_compliance_ = std::max(1.0, compliance);

  // 3D Sensitivity Cone Filter (prevents checkerboarding!)
  auto vid = [&](int ix, int iy, int iz) {
    return ix + topo_nx_ * (iy + topo_ny_ * iz);
  };
  std::vector<double> filt(static_cast<std::size_t>(n), 0.0);
  for (int iz = 0; iz < topo_nz_; ++iz) {
    for (int iy = 0; iy < topo_ny_; ++iy) {
      for (int ix = 0; ix < topo_nx_; ++ix) {
        double num = 0.0, den = 0.0;
        for (int dz = -1; dz <= 1; ++dz) {
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = ix + dx, ny = iy + dy, nz = iz + dz;
              if (nx < 0 || nx >= topo_nx_ || ny < 0 || ny >= topo_ny_ || nz < 0 || nz >= topo_nz_) continue;
              const double dist = std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz));
              const double wt = std::max(0.0, 1.65 - dist);
              const int j = vid(nx, ny, nz);
              num += wt * raw_sens[static_cast<std::size_t>(j)];
              den += wt;
            }
          }
        }
        filt[static_cast<std::size_t>(vid(ix, iy, iz))] = num / std::max(1.0e-9, den);
      }
    }
  }

  // Optimality Criteria (OC) Bisection for exact Lagrange multiplier meeting target volume fraction!
  double lo = 1.0e-7, hi = 1.0e5;
  for (int b = 0; b < 26; ++b) {
    const double mid = 0.5 * (lo + hi);
    double v_sum = 0.0;
    for (int i = 0; i < n; ++i) {
      const double rho_old = topo_[static_cast<std::size_t>(i)].density;
      const double be = std::sqrt(std::max(1.0e-9, filt[static_cast<std::size_t>(i)] / mid));
      const double rho_new = clampVal(rho_old * be, std::max(0.02, rho_old - 0.18), std::min(1.0, rho_old + 0.18));
      v_sum += rho_new;
    }
    if (v_sum / static_cast<double>(n) > v_tgt) lo = mid;
    else hi = mid;
  }
  const double l_opt = 0.5 * (lo + hi);
  int solid_cnt = 0;
  double v_sum = 0.0;
  for (int i = 0; i < n; ++i) {
    auto& vx = topo_[static_cast<std::size_t>(i)];
    const double be = std::sqrt(std::max(1.0e-9, filt[static_cast<std::size_t>(i)] / l_opt));
    vx.density = clampVal(vx.density * be, std::max(0.02, vx.density - 0.18), std::min(1.0, vx.density + 0.18));
    v_sum += vx.density;
    if (vx.density >= 0.48) ++solid_cnt;
  }

  time_s_ += 0.1;
  summary_.sim_time_s = time_s_;
  summary_.topo_solid_voxels = solid_cnt;
  summary_.topo_total_voxels = n;
  summary_.achieved_vol_frac = v_sum / std::max(1, n);
  const double gain = clampVal(initial_compliance_ / std::max(1.0e-6, compliance), 1.0, 4.5);
  summary_.stiffness_to_mass_gain = gain / std::max(0.2, summary_.achieved_vol_frac);
  summary_.compliance_reduction_pct = clampVal((1.0 - 1.0 / gain) * 100.0, 0.0, 88.0);
}

void ArchTopoSeismicSolver::evaluatePileSoil() {
  // Eurocode 7 layered soil: 0..4 m soft clay, 4..10 m saturated loose sand (liquefiable!), >10 m dense gravel/rock
  const double L = clampVal(cfg_.pile_length_m, 4.0, 35.0);
  const double D = clampVal(cfg_.pile_diameter_m, 0.25, 1.80);
  const double Ap = 0.25 * kPi * D * D;
  const double perim = kPi * D;

  const double L_clay = std::min(L, 4.0);
  const double L_sand = clampVal(L - 4.0, 0.0, 6.0);
  const double L_rock = std::max(0.0, L - 10.0);

  // Seed-Idriss Cyclic Stress Ratio (CSR) vs Cyclic Resistance Ratio (CRR) in saturated sand layer
  const double pga = clampVal(cfg_.seismic_pga_g, 0.02, 1.20);
  const double z_sand = 6.5;
  const double zw = clampVal(cfg_.water_table_depth_m, 0.0, 12.0);
  const double sigma_v = 19.2 * z_sand;
  const double u_pore = 9.81 * std::max(0.0, z_sand - zw);
  const double sigma_v_eff = std::max(15.0, sigma_v - u_pore);
  const double r_d = 1.0 - 0.015 * z_sand;
  const double csr = 0.65 * pga * (sigma_v / sigma_v_eff) * r_d;
  const double crr = (zw < 7.0) ? 0.165 : 0.45;  // Loose saturated sand CRR ~ 0.165 (N1,60 ~ 14)
  const double fs_liq = clampVal(crr / std::max(0.01, csr), 0.15, 5.0);
  const bool liquefied = (fs_liq < 1.0);

  // Pile shaft skin friction + base end-bearing [kN] (sand shaft friction collapses to 15% when liquefied!)
  const double qs_sand = liquefied ? 8.0 : 58.0;
  const double Q_shaft = perim * (L_clay * 32.0 + L_sand * qs_sand + L_rock * 185.0);
  const double qb = (L > 10.0) ? 4800.0 : (liquefied ? 420.0 : 1950.0);
  const double Q_tip = Ap * qb;
  const double Q_ult = Q_shaft + Q_tip;
  const double Q_design = Q_ult / 1.45;  // EC7 partial factor

  const double applied_kn = clampVal(cfg_.load_kn * 18.0, 100.0, 9000.0);
  const double util = applied_kn / std::max(10.0, Q_design);
  const double settle_mm = clampVal(4.5 * util * (1.0 + 3.2 * std::max(0.0, util - 0.7)) * (liquefied ? 2.8 : 1.0), 1.0, 280.0);

  summary_.sim_time_s = time_s_;
  summary_.pile_capacity_kn = Q_design;
  summary_.pile_settlement_mm = settle_mm;
  summary_.liquefaction_fs = fs_liq;
  summary_.soil_liquefied = liquefied;
}

void ArchTopoSeismicSolver::stepSeismicCollapse(double dt_s) {
  const double dt = clampVal(dt_s, 0.005, 0.04);
  time_s_ += dt;
  const double pga = clampVal(cfg_.seismic_pga_g, 0.05, 1.50);

  // Synthetic realistic El Centro (1940) / Kobe (1995) strong-motion pulse envelope
  const double f1 = (cfg_.quake_record == 1) ? 1.45 : 2.15;
  const double f2 = (cfg_.quake_record == 1) ? 3.20 : 4.70;
  const double env = std::exp(-0.22 * (time_s_ - 2.2) * (time_s_ - 2.2)) * std::min(1.0, time_s_ * 1.4);
  const double ag_g = pga * env * (0.65 * std::sin(2.0 * kPi * f1 * time_s_) + 0.35 * std::cos(2.0 * kPi * f2 * time_s_));
  const double ag_ms2 = ag_g * 9.81;

  double max_drift = 0.0;
  int collapsed = 0;

  for (std::size_t i = 0; i < slabs_.size(); ++i) {
    auto& sl = slabs_[i];
    const double base_x = (i == 0) ? 0.0 : slabs_[i - 1].x;
    const double floor_min_y = (i == 0) ? 0.35 : (slabs_[i - 1].y + 0.48);

    if (!sl.collapsed) {
      // Inter-story lateral shear stiffness (lower stories carry higher gravity P-Delta demand!)
      const double story_stiff = 26.0 * (1.0 - 0.08 * static_cast<double>(i));
      const double rel_x = sl.x - base_x;
      const double ax = -story_stiff * rel_x - 2.4 * sl.vx - ag_ms2 * (1.0 + 0.14 * static_cast<double>(i));
      sl.vx += ax * dt;
      sl.x += sl.vx * dt;
      sl.drift_ratio = std::abs(sl.x - base_x) / 3.1;
      max_drift = std::max(max_drift, sl.drift_ratio * 100.0);

      // Column plastic hinge collapse when drift exceeds 2.6% OR story below already pancaked!
      const bool below_collapsed = (i > 0 && slabs_[i - 1].collapsed);
      if (sl.drift_ratio > 0.026 || below_collapsed) {
        sl.collapsed = true;
        sl.tilt_rad = (sl.x >= base_x ? 1.0 : -1.0) * 0.085;
      }
    } else {
      // Progressive pancake vertical free-fall + inelastic slab-on-slab impact!
      sl.vy -= 9.81 * dt;
      sl.y += sl.vy * dt;
      sl.x += sl.vx * 0.4 * dt;
      if (sl.y <= floor_min_y) {
        sl.y = floor_min_y;
        sl.vy = -0.12 * sl.vy;
        sl.vx *= 0.65;
      }
      max_drift = std::max(max_drift, sl.drift_ratio * 100.0);
      ++collapsed;
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.ground_accel_g = ag_g;
  summary_.max_drift_pct = std::max(summary_.max_drift_pct, max_drift);
  summary_.collapsed_stories = collapsed;
  summary_.total_stories = static_cast<int>(slabs_.size());
  summary_.pancake_collapse = (collapsed > 0);
}

ArchTopoSeismicSummary ArchTopoSeismicSolver::step(double dt_s) {
  if (cfg_.mode == ArchTopoSeismicMode::TopologyOpt3DSimp) {
    runSimpIteration();
  } else if (cfg_.mode == ArchTopoSeismicMode::PileSoilLiquefaction) {
    evaluatePileSoil();
  } else {
    stepSeismicCollapse(dt_s);
  }
  return summary_;
}

std::string ArchTopoSeismicSolver::exportTopologyStl() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(5);
  os << "solid ms_simp_topology_3d\n";
  const double hx = 0.56 / std::max(1, topo_nx_ - 1) * 0.48;
  const double hy = 0.24 / std::max(1, topo_ny_ - 1) * 0.48;
  const double hz = 0.16 / std::max(1, topo_nz_ - 1) * 0.48;

  auto emitTri = [&](double nx, double ny, double nz,
                     double x1, double y1, double z1,
                     double x2, double y2, double z2,
                     double x3, double y3, double z3) {
    os << "  facet normal " << nx << ' ' << ny << ' ' << nz << "\n"
       << "    outer loop\n"
       << "      vertex " << x1 << ' ' << y1 << ' ' << z1 << "\n"
       << "      vertex " << x2 << ' ' << y2 << ' ' << z2 << "\n"
       << "      vertex " << x3 << ' ' << y3 << ' ' << z3 << "\n"
       << "    endloop\n  endfacet\n";
  };

  for (const auto& vx : topo_) {
    if (vx.density < 0.48) continue;
    const double x0 = vx.x - hx, x1 = vx.x + hx;
    const double y0 = vx.y - hy, y1 = vx.y + hy;
    const double z0 = vx.z - hz, z1 = vx.z + hz;
    // Emit 12 triangles for each solid voxel box
    emitTri(0, 0, 1, x0, y0, z1, x1, y0, z1, x1, y1, z1);
    emitTri(0, 0, 1, x0, y0, z1, x1, y1, z1, x0, y1, z1);
    emitTri(0, 0, -1, x1, y0, z0, x0, y0, z0, x0, y1, z0);
    emitTri(0, 0, -1, x1, y0, z0, x0, y1, z0, x1, y1, z0);
    emitTri(1, 0, 0, x1, y0, z1, x1, y0, z0, x1, y1, z0);
    emitTri(1, 0, 0, x1, y0, z1, x1, y1, z0, x1, y1, z1);
    emitTri(-1, 0, 0, x0, y0, z0, x0, y0, z1, x0, y1, z1);
    emitTri(-1, 0, 0, x0, y0, z0, x0, y1, z1, x0, y1, z0);
    emitTri(0, 1, 0, x0, y1, z1, x1, y1, z1, x1, y1, z0);
    emitTri(0, 1, 0, x0, y1, z1, x1, y1, z0, x0, y1, z0);
    emitTri(0, -1, 0, x0, y0, z0, x1, y0, z0, x1, y0, z1);
    emitTri(0, -1, 0, x0, y0, z0, x1, y0, z1, x0, y0, z1);
  }
  os << "endsolid ms_simp_topology_3d\n";
  return os.str();
}

}  // namespace ms

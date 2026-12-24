// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/road_pavement_v3_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

RoadPavementV3Solver::RoadPavementV3Solver(const RoadPavementV3Config& cfg) : cfg_(cfg) {
  reset();
}

void RoadPavementV3Solver::configure(const RoadPavementV3Config& cfg) {
  cfg_ = cfg;
  reset();
}

void RoadPavementV3Solver::reset() {
  time_s_ = 0.0;
  evaluate();
}

void RoadPavementV3Solver::evaluate() {
  cells_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;

  const double load_kn = clampV(cfg_.axle_load_kn, 40.0, 280.0);
  const double tc = clampV(cfg_.surface_temp_c, -28.0, 65.0);
  const double moist = clampV(cfg_.subgrade_moisture, 0.05, 1.0);
  const double geo_fac = cfg_.geogrid_reinforced ? 0.62 : 1.0;
  const double track_fac = (cfg_.vehicle_kind == 1) ? 1.38 : 1.0;

  // WLF temperature-dependent HMA modulus + spring-thaw subgrade softening + sub-zero frost heave!
  const double e_hma_mpa = clampV(6200.0 * std::exp(-0.068 * (tc - 15.0)), 220.0, 22000.0);
  const double frost_heave_mm = (tc < -1.0) ? clampV((-tc) * 1.45 * moist * (cfg_.geogrid_reinforced ? 0.72 : 1.0), 0.0, 42.0) : 0.0;
  // Subgrade resilient modulus drops sharply during wet spring thaw (0..10 C + high moisture)!
  const double thaw_pen = (tc >= 0.0 && tc <= 12.0) ? (1.0 - 0.58 * moist) : (1.0 - 0.35 * moist);
  const double e_sub_mpa = clampV(115.0 * thaw_pen * (tc < -2.0 ? 3.2 : 1.0), 18.0, 420.0);

  // Multi-layer Burmister tensile strain at bottom of HMA + Asphalt Institute MS-1 fatigue law
  const double eps_t = (load_kn / 100.0) * track_fac * geo_fac * (1450.0 / std::max(250.0, e_hma_mpa)) *
                       std::pow(80.0 / std::max(20.0, e_sub_mpa), 0.35) * 2.1e-4;
  const double e_psi = e_hma_mpa * 145.0377;
  const double n_esal = std::max(500.0, 0.0796 * std::pow(std::max(1.0e-5, eps_t), -3.291) * std::pow(e_psi, -0.854));
  const double miner = clampV(80000.0 / n_esal, 0.02, 2.8);

  const double rut_mm = clampV(2.1 * std::pow(load_kn / 80.0, 1.5) * track_fac * geo_fac *
                               std::exp(0.052 * (tc - 18.0)) * (85.0 / std::max(22.0, e_sub_mpa)), 0.3, 52.0);
  const double edge_mm = rut_mm * 1.32 + frost_heave_mm * 0.45;
  const double allig_pct = clampV((miner - 0.30) * 62.0 + frost_heave_mm * 1.1, 0.0, 99.0);
  const double pothole_pct = clampV(allig_pct * 0.65 * moist + (frost_heave_mm > 12.0 ? 28.0 : 0.0), 0.0, 100.0);

  summary_.hma_modulus_mpa = e_hma_mpa;
  summary_.subgrade_modulus_mpa = e_sub_mpa;
  summary_.frost_heave_mm = frost_heave_mm;
  summary_.rut_depth_mm = rut_mm;
  summary_.edge_dropoff_mm = edge_mm;
  summary_.alligator_crack_pct = allig_pct;
  summary_.pothole_risk_pct = pothole_pct;
  summary_.remaining_life_esals = n_esal;
  summary_.pavement_failed = (rut_mm >= 12.5 || allig_pct >= 35.0 || frost_heave_mm >= 20.0);

  // Build 4-layer 3D pavement cross-section (HMA, Aggregate Base, Geogrid, Subgrade) + moving vehicle!
  const double veh_x = -0.34 + std::fmod(time_s_ * 0.32, 0.68);
  for (int ix = -3; ix <= 3; ++ix) {
    const double x = static_cast<double>(ix) * 0.11;
    const double wave = std::exp(-((x - veh_x) * (x - veh_x)) / 0.022);
    const double heave = frost_heave_mm * 0.0012;
    for (int iz = -1; iz <= 1; ++iz) {
      const double z = static_cast<double>(iz) * 0.12;
      const bool in_rut = (iz != 0);
      const double dy = in_rut ? (-rut_mm * 0.0014 - wave * 0.012) : (rut_mm * 0.0004 + heave);
      cells_.push_back({0, x, 0.04 + dy, z, 0.104, 0.032, 0.112, rut_mm, in_rut ? allig_pct * 0.01 : 0.08, tc});
      cells_.push_back({1, x, -0.01 + dy * 0.5, z, 0.104, 0.045, 0.112, rut_mm * 0.5, 0.1, tc * 0.6});
      cells_.push_back({3, x, -0.07 + heave * 0.8, z, 0.104, 0.065, 0.112, frost_heave_mm, moist, std::min(tc, 4.0)});
    }
  }
  if (cfg_.geogrid_reinforced) {
    cells_.push_back({2, 0.0, -0.036, 0.0, 0.74, 0.008, 0.36, 0.0, 0.0, tc * 0.4});
  }
  // Moving multi-axle trailer bogies or tracked tank hull
  const int n_axles = (cfg_.vehicle_kind == 1) ? 5 : 4;
  for (int a = 0; a < n_axles; ++a) {
    cells_.push_back({4, veh_x - a * 0.09, 0.11, 0.12, 0.068, 0.068, 0.055, load_kn, 0.0, 45.0});
    cells_.push_back({4, veh_x - a * 0.09, 0.11, -0.12, 0.068, 0.068, 0.055, load_kn, 0.0, 45.0});
  }
}

RoadPavementV3Summary RoadPavementV3Solver::step(double dt_s) {
  time_s_ += clampV(dt_s, 0.005, 0.05);
  evaluate();
  return summary_;
}

}  // namespace ms

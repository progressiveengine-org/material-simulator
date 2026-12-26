// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/spall_liner_rubber_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiR = 3.14159265358979323846;
constexpr double kDegToRadR = kPiR / 180.0;
}  // namespace

SpallLinerMaterial parseSpallLinerMaterial(std::string_view name) noexcept {
  if (name == "none_bare_steel" || name == "none" || name == "bare") return SpallLinerMaterial::NoneBareSteel;
  if (name == "rubber_kevlar" || name == "kevlar") return SpallLinerMaterial::RubberKevlar;
  if (name == "uhmwpe_dyneema" || name == "uhmwpe" || name == "dyneema") return SpallLinerMaterial::UhmwpeDyneema;
  return SpallLinerMaterial::BallisticRubber;
}

SpallThreatScenario parseSpallThreatScenario(std::string_view name) noexcept {
  if (name == "hesh_hopkinson" || name == "hesh" || name == "spall_only") return SpallThreatScenario::HeshHopkinsonScab;
  if (name == "heat_jet_spall" || name == "heat") return SpallThreatScenario::HeatJetSpall;
  return SpallThreatScenario::ApfsdsPerforation;
}

SpallLinerRubber3DSolver::SpallLinerRubber3DSolver(const SpallLinerConfig& cfg) {
  configure(cfg);
}

double SpallLinerRubber3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

SpallLinerRubber3DSolver::LinerProps SpallLinerRubber3DSolver::linerProps() const noexcept {
  LinerProps p{};
  const double th_scale = std::clamp(cfg_.liner_thickness_mm / 35.0, 0.28, 1.85);
  if (cfg_.liner == SpallLinerMaterial::BallisticRubber) {
    // Thick EPDM / Neoprene ballistic rubber: high stretch, huge deep 80-150 mm pockets, strong viscoelastic hysteresis!
    p.areal_density_kgm2 = 46.0 * th_scale;
    p.wave_speed_vis = 1.15;
    p.nl_stiffness = 3.2;
    p.visc_damping = 4.2;
    p.lap_damping = 0.008;
    p.v50_ref_ms = 690.0 * std::pow(th_scale, 0.62);
    p.tear_strain = 2.40;
    p.cone_narrow_factor = 0.44;
  } else if (cfg_.liner == SpallLinerMaterial::RubberKevlar) {
    // Rubber-encapsulated Kevlar 29 aramid laminate: high tensile catch rate (~86%) & stiffer ~45-85 mm pockets!
    p.areal_density_kgm2 = 40.0 * th_scale;
    p.wave_speed_vis = 1.75;
    p.nl_stiffness = 6.5;
    p.visc_damping = 4.8;
    p.lap_damping = 0.010;
    p.v50_ref_ms = 940.0 * std::pow(th_scale, 0.65);
    p.tear_strain = 1.75;
    p.cone_narrow_factor = 0.30;
  } else if (cfg_.liner == SpallLinerMaterial::UhmwpeDyneema) {
    // Ultra-High-Molecular-Weight Polyethylene (Dyneema): lightest, ultra-high V50 (~93% catch rate, crisp ~35-65 mm pockets!)
    p.areal_density_kgm2 = 28.0 * th_scale;
    p.wave_speed_vis = 2.25;
    p.nl_stiffness = 9.0;
    p.visc_damping = 5.2;
    p.lap_damping = 0.012;
    p.v50_ref_ms = 1120.0 * std::pow(th_scale, 0.65);
    p.tear_strain = 1.50;
    p.cone_narrow_factor = 0.24;
  } else {
    // Bare steel (no spall liner)
    p.v50_ref_ms = 0.0;
    p.cone_narrow_factor = 1.0;
  }
  return p;
}

void SpallLinerRubber3DSolver::configure(const SpallLinerConfig& cfg) {
  cfg_ = cfg;
  cfg_.liner_thickness_mm = std::clamp(cfg_.liner_thickness_mm, 10.0, 60.0);
  cfg_.impact_severity = std::clamp(cfg_.impact_severity, 0.6, 1.5);
  cfg_.liner_gap_mm = std::clamp(cfg_.liner_gap_mm, 10.0, 80.0);
  reset();
}

void SpallLinerRubber3DSolver::reset() {
  launched_ = false;
  time_s_ = 0.0;
  rng_ = 0xB411157Cu;

  const std::size_t nn = static_cast<std::size_t>(kGridN * kGridN);
  const std::size_t nc = static_cast<std::size_t>((kGridN - 1) * (kGridN - 1));
  u_.assign(nn, 0.0);
  v_.assign(nn, 0.0);
  peak_u_.assign(nn, 0.0);
  strain_.assign(nn, 0.0);
  torn_.assign(nc, 0u);
  frags_.clear();

  summary_ = SpallLinerSummary{};
  summary_.liner_thickness_mm = cfg_.liner_thickness_mm;
  summary_.liner_gap_mm = cfg_.liner_gap_mm;
  summary_.cutaway_mode = cfg_.cutaway_mode;
  summary_.liner_name = (cfg_.liner == SpallLinerMaterial::NoneBareSteel)    ? "None (Bare Steel RHA)"
                      : (cfg_.liner == SpallLinerMaterial::BallisticRubber)  ? "Ballistic Rubber (EPDM)"
                      : (cfg_.liner == SpallLinerMaterial::RubberKevlar)     ? "Rubber + Kevlar Aramid"
                                                                             : "UHMWPE Dyneema Liner";
  summary_.threat_name = (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab) ? "HESH / Hopkinson Scabbing"
                       : (cfg_.threat == SpallThreatScenario::HeatJetSpall)      ? "HEAT Behind-Armor Spray"
                                                                                 : "APFSDS Perforation Spall";
  summary_.bare_cone_half_deg = (cfg_.threat == SpallThreatScenario::HeatJetSpall) ? 35.0
                              : (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab) ? 31.0 : 32.0;
  summary_.liner_cone_half_deg = summary_.bare_cone_half_deg * linerProps().cone_narrow_factor;
  summary_.outcome = "SPALL LINER TEST RIG ARMED";
}

void SpallLinerRubber3DSolver::spawnSpallCloud() {
  frags_.clear();
  const int n_frags = (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab) ? 68 : 80;
  frags_.reserve(static_cast<std::size_t>(n_frags));
  const double sev = cfg_.impact_severity;
  const double max_half_rad = summary_.bare_cone_half_deg * kDegToRadR;
  double total_ke_kj = 0.0;

  for (int i = 0; i < n_frags; ++i) {
    SpallLinerFragment3D f{};
    const bool has_core = (cfg_.threat != SpallThreatScenario::HeshHopkinsonScab);
    f.is_main_core = (has_core && i == 0);
    if (f.is_main_core) {
      f.launch_angle_deg = 0.8;
      f.initial_speed_ms = ((cfg_.threat == SpallThreatScenario::HeatJetSpall) ? 2600.0 : 1480.0) * sev;
      f.mass_g = (cfg_.threat == SpallThreatScenario::HeatJetSpall) ? 45.0 : 185.0;
      f.radius_m = (cfg_.threat == SpallThreatScenario::HeatJetSpall) ? 0.018 : 0.026;
      const double vis_v = 2.65;
      f.vx = vis_v;
      f.vy = 0.02;
      f.vz = 0.0;
    } else {
      // Physically stratified behind-armor spall cone: fast small fragments near axis, slower heavier shards on outer skirt!
      const double u_ang = std::sqrt(nextRand());  // Uniform solid-angle distribution inside cone
      const double theta = u_ang * max_half_rad;
      const double az = nextRand() * 2.0 * kPiR;
      f.launch_angle_deg = theta / kDegToRadR;

      const double base_v = (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab)
                                ? (310.0 + 360.0 * (1.0 - 0.55 * u_ang) + 95.0 * nextRand())
                                : (360.0 + 620.0 * (1.0 - 0.62 * u_ang) + 140.0 * nextRand());
      f.initial_speed_ms = base_v * sev;
      f.mass_g = (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab && i <= 4)
                     ? (42.0 + 38.0 * nextRand())  // Heavy Hopkinson scab plates!
                     : (2.5 + 18.0 * nextRand());
      f.radius_m = std::clamp(0.011 + 0.0042 * std::cbrt(f.mass_g), 0.012, 0.032);

      // Slow-motion visual speed (~250x time dilation so rubber tenting & waves are crystal clear!)
      const double vis_v = std::clamp(f.initial_speed_ms * 0.00215, 0.65, 2.45);
      f.vx = vis_v * std::cos(theta);
      f.vy = vis_v * std::sin(theta) * std::sin(az);
      f.vz = vis_v * std::sin(theta) * std::cos(az);
    }
    f.x = kArmorBackX + 0.015 + 0.025 * nextRand();
    f.y = kPlateCenterY + (nextRand() - 0.5) * 0.06;
    f.z = (nextRand() - 0.5) * 0.06;
    f.current_speed_ms = f.initial_speed_ms;
    f.rx = nextRand() * 6.28; f.ry = nextRand() * 6.28; f.rz = nextRand() * 6.28;
    f.wx = (nextRand() - 0.5) * 14.0;
    f.wy = (nextRand() - 0.5) * 14.0;
    f.wz = (nextRand() - 0.5) * 14.0;
    f.active = true;
    total_ke_kj += 0.5 * (f.mass_g * 1e-3) * f.initial_speed_ms * f.initial_speed_ms * 1e-3;
    frags_.push_back(f);
  }
  summary_.total_fragments = static_cast<int>(frags_.size());
  summary_.total_spall_ke_kj = total_ke_kj;
}

void SpallLinerRubber3DSolver::fire() {
  reset();
  launched_ = true;
  summary_.impacted = true;
  spawnSpallCloud();
  summary_.outcome = "BEHIND-ARMOR SPALL CONE LAUNCHED!";
}

void SpallLinerRubber3DSolver::stepMembraneSubstep(double sub_dt) {
  if (cfg_.liner == SpallLinerMaterial::NoneBareSteel) return;
  const auto lp = linerProps();
  const double dx = kPlateSpanM / static_cast<double>(kGridN - 1);
  const double inv_dx2 = 1.0 / (dx * dx);
  const double c2 = lp.wave_speed_vis * lp.wave_speed_vis;

  std::vector<double> u_next = u_;
  std::vector<double> v_next = v_;

  const double perm_ratio = (cfg_.liner == SpallLinerMaterial::BallisticRubber) ? 0.62
                          : (cfg_.liner == SpallLinerMaterial::RubberKevlar)    ? 0.56 : 0.50;
  for (int iy = 1; iy < kGridN - 1; ++iy) {
    for (int iz = 1; iz < kGridN - 1; ++iz) {
      const int idx = iy * kGridN + iz;
      const double uc = u_[idx];
      const double vc = v_[idx];
      const double rest_u = peak_u_[idx] * perm_ratio;
      // Elastic membrane tension acts on elastic deviation (u - rest_u) so viscoelastic catching pouches stay visibly bulged!
      const double el_c = uc - rest_u;
      const double el_l = u_[idx - 1] - peak_u_[idx - 1] * perm_ratio;
      const double el_r = u_[idx + 1] - peak_u_[idx + 1] * perm_ratio;
      const double el_d = u_[idx - kGridN] - peak_u_[idx - kGridN] * perm_ratio;
      const double el_u = u_[idx + kGridN] - peak_u_[idx + kGridN] * perm_ratio;
      const double lap_el = (el_l + el_r + el_d + el_u - 4.0 * el_c) * inv_dx2;
      const double lap_v = (v_[idx - 1] + v_[idx + 1] + v_[idx - kGridN] + v_[idx + kGridN] - 4.0 * vc) * inv_dx2;
      const double gx = (u_[idx + 1] - u_[idx - 1]) / (2.0 * dx);
      const double gy = (u_[idx + kGridN] - u_[idx - kGridN]) / (2.0 * dx);
      const double grad2 = gx * gx + gy * gy;

      // Nonlinear Mooney-Rivlin stiffening + Kelvin-Voigt viscoelastic hysteresis + stretched rubber catching pouches!
      const double nl_mult = std::min(4.5, 1.0 + lp.nl_stiffness * grad2);
      const double restore_k = (cfg_.liner == SpallLinerMaterial::BallisticRubber) ? 14.0 : 24.0;
      const double acc = c2 * nl_mult * lap_el - restore_k * el_c - lp.visc_damping * vc + lp.lap_damping * lap_v;

      double vn = vc + acc * sub_dt;
      vn = std::clamp(vn, -6.0, 6.0);
      double un = uc + vn * sub_dt;
      un = std::clamp(un, -0.03, 0.24);
      v_next[idx] = vn;
      u_next[idx] = un;
      if (un > peak_u_[idx]) peak_u_[idx] = un;
      const double st = std::sqrt(grad2);
      if (st > strain_[idx]) strain_[idx] = st;
    }
  }
  u_.swap(u_next);
  v_.swap(v_next);
}

SpallLinerSummary SpallLinerRubber3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.030);
  if (!launched_ || dt <= 0.0) return summary_;

  time_s_ += dt;
  summary_.sim_time_s = time_s_;
  summary_.cutaway_mode = cfg_.cutaway_mode;

  const auto lp = linerProps();
  const bool has_liner = (cfg_.liner != SpallLinerMaterial::NoneBareSteel);
  const double lx0 = linerRestX();
  const double half_s = 0.5 * kPlateSpanM;
  const double dx = kPlateSpanM / static_cast<double>(kGridN - 1);

  // 1. Advance all 80 individual 3D spall fragments & couple two-way with the 40x40 rubber membrane!
  int n_caught = 0;
  int n_pen = 0;
  int n_flight = 0;
  double ke_abs_kj = 0.0;
  double max_exit_ang_deg = 0.0;
  summary_.crew_hits[0] = summary_.crew_hits[1] = summary_.crew_hits[2] = 0;

  for (auto& f : frags_) {
    if (!f.active) continue;

    if (f.caught_in_liner) {
      // Fragment is physically embedded inside its stretched rubber pocket -- oscillates live with the membrane!
      const int idx = f.catch_iy * kGridN + f.catch_ix;
      const double t_vis = std::clamp(cfg_.liner_thickness_mm * 1e-3 * 1.15, 0.016, 0.068);
      f.x = lx0 + u_[idx] + 0.5 * t_vis - 0.003;
      f.y = kPlateCenterY + f.catch_local_y;
      f.z = f.catch_local_z;
      ++n_caught;
      ke_abs_kj += 0.5 * (f.mass_g * 1e-3) * f.initial_speed_ms * f.initial_speed_ms * 1e-3;
      continue;
    }

    if (f.hit_crew) {
      ++n_pen;
      if (f.crew_zone_hit >= 0 && f.crew_zone_hit < 3) summary_.crew_hits[f.crew_zone_hit]++;
      if (!f.is_main_core) max_exit_ang_deg = std::max(max_exit_ang_deg, f.launch_angle_deg);
      continue;
    }

    const double prev_x = f.x;
    f.vy -= 0.45 * dt;  // Mild slow-motion gravity
    f.x += f.vx * dt;
    f.y += f.vy * dt;
    f.z += f.vz * dt;
    f.rx += f.wx * dt; f.ry += f.wy * dt; f.rz += f.wz * dt;

    // Two-way impact against 40x40 Hyperelastic Spall Liner!
    if (has_liner && !f.passed_liner && f.x >= lx0 && prev_x <= lx0 + 0.14) {
      const double ly = f.y - kPlateCenterY;
      const double lz = f.z;
      const int iy = std::clamp(static_cast<int>(std::round((ly + half_s) / dx)), 1, kGridN - 2);
      const int iz = std::clamp(static_cast<int>(std::round((lz + half_s) / dx)), 1, kGridN - 2);

      // Oblique fragments traverse thicker effective rubber (h / cos(theta)) -> outer skirt is caught tightly!
      const double cos_ob = std::max(0.55, std::cos(f.launch_angle_deg * kDegToRadR));
      const double mass_factor = std::pow(10.0 / std::max(2.0, f.mass_g), 0.24);
      const double v50_frag = lp.v50_ref_ms * mass_factor / cos_ob;

      // Transfer realistic kinetic impulse into 5x5 Gaussian membrane neighborhood -> launches deep 80-150 mm tenting pockets!
      const double imp_scale = (cfg_.liner == SpallLinerMaterial::BallisticRubber) ? 3.40
                             : (cfg_.liner == SpallLinerMaterial::RubberKevlar)    ? 2.15 : 1.55;
      const double base_imp = std::clamp((f.mass_g / 12.0) * (f.initial_speed_ms / 700.0) * imp_scale, 1.05, 5.2);
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dz = -2; dz <= 2; ++dz) {
          const int ny = std::clamp(iy + dy, 1, kGridN - 2);
          const int nz = std::clamp(iz + dz, 1, kGridN - 2);
          const double r2 = static_cast<double>(dy * dy + dz * dz);
          const double w = std::exp(-0.42 * r2);
          v_[ny * kGridN + nz] = std::min(5.5, v_[ny * kGridN + nz] + base_imp * w);
        }
      }

      if (!f.is_main_core && f.initial_speed_ms <= v50_frag) {
        // CAUGHT & EMBEDDED IN RUBBER LINER!
        f.caught_in_liner = true;
        f.current_speed_ms = 0.0;
        f.vx = f.vy = f.vz = 0.0;
        f.catch_iy = iy;
        f.catch_ix = iz;
        f.catch_local_y = ly;
        f.catch_local_z = lz;
        const double t_vis = std::clamp(cfg_.liner_thickness_mm * 1e-3 * 1.15, 0.016, 0.068);
        f.x = lx0 + u_[iy * kGridN + iz] + 0.5 * t_vis - 0.003;
        ++n_caught;
        ke_abs_kj += 0.5 * (f.mass_g * 1e-3) * f.initial_speed_ms * f.initial_speed_ms * 1e-3;
        continue;
      } else {
        // OVER-V50 FRAGMENT OR MAIN CORE TEARS REAL HOLE IN RUBBER & EXITS WITH NARROWED CONE!
        f.passed_liner = true;
        const double v_res = std::sqrt(std::max(4000.0, f.initial_speed_ms * f.initial_speed_ms - 0.78 * v50_frag * v50_frag));
        const double ke_lost = 0.5 * (f.mass_g * 1e-3) * (f.initial_speed_ms * f.initial_speed_ms - v_res * v_res) * 1e-3;
        ke_abs_kj += std::max(0.0, ke_lost);
        const double ratio = std::clamp(v_res / std::max(1.0, f.initial_speed_ms), 0.25, 0.95);
        f.current_speed_ms = v_res;
        f.vx *= ratio;
        f.vy *= ratio * lp.cone_narrow_factor;
        f.vz *= ratio * lp.cone_narrow_factor;
        f.launch_angle_deg *= lp.cone_narrow_factor;

        // Tear actual membrane cells around puncture point so open hole appears in 3D mesh!
        const int r_tear = f.is_main_core ? 2 : 1;
        for (int dy = -r_tear; dy <= r_tear - 1; ++dy) {
          for (int dz = -r_tear; dz <= r_tear - 1; ++dz) {
            const int cy = std::clamp(iy + dy, 0, kGridN - 2);
            const int cz = std::clamp(iz + dz, 0, kGridN - 2);
            torn_[cy * (kGridN - 1) + cz] = 1u;
          }
        }
      }
    }

    // Check arrival at Armored Crew Compartment Wall (x = kCrewWallX = 1.48 m)!
    if (f.x >= kCrewWallX) {
      f.x = kCrewWallX - 0.015;
      f.vx = f.vy = f.vz = 0.0;
      f.hit_crew = true;
      ++n_pen;
      if (!f.is_main_core) max_exit_ang_deg = std::max(max_exit_ang_deg, f.launch_angle_deg);
      // 3 crew silhouette zones across the interior cabin width: Driver (-0.45), Gunner (0.0), Commander (+0.45)
      if (f.y >= 1.05 && f.y <= 2.25) {
        if (f.z >= -0.66 && f.z <= -0.22) f.crew_zone_hit = 0;
        else if (f.z > -0.22 && f.z < +0.22) f.crew_zone_hit = 1;
        else if (f.z >= +0.22 && f.z <= +0.66) f.crew_zone_hit = 2;
      }
      if (f.crew_zone_hit >= 0 && f.crew_zone_hit < 3) summary_.crew_hits[f.crew_zone_hit]++;
      continue;
    }

    if (f.passed_liner || !has_liner) ++n_pen;
    ++n_flight;
  }

  // 2. Step 40x40 Mooney-Rivlin rubber membrane PDE (8 CFL-safe substeps per frame!)
  constexpr int kSub = 8;
  const double sub_dt = dt / static_cast<double>(kSub);
  for (int s = 0; s < kSub; ++s) stepMembraneSubstep(sub_dt);

  // 3. Gather live membrane statistics, torn cell count & crew survivability index!
  double max_u = 0.0, max_st = 0.0;
  for (std::size_t i = 0; i < u_.size(); ++i) {
    if (u_[i] > max_u) max_u = u_[i];
    if (strain_[i] > max_st) max_st = strain_[i];
  }
  int n_torn = 0;
  for (std::uint8_t tc : torn_) if (tc) ++n_torn;

  summary_.fragments_caught = n_caught;
  summary_.fragments_penetrated = n_pen;
  summary_.fragments_in_flight = n_flight;
  const int non_core = std::max(1, summary_.total_fragments - (cfg_.threat == SpallThreatScenario::HeshHopkinsonScab ? 0 : 1));
  summary_.catch_rate_pct = std::clamp(100.0 * static_cast<double>(n_caught) / static_cast<double>(non_core), 0.0, 100.0);
  summary_.max_membrane_bulge_mm = max_u * 1000.0;
  summary_.peak_stretch_pct = std::clamp(max_st * 100.0, 0.0, 320.0);
  summary_.ke_absorbed_kj = ke_abs_kj;
  summary_.torn_cells = n_torn;
  if (max_exit_ang_deg > 1.0) summary_.liner_cone_half_deg = max_exit_ang_deg;

  // Crew survival across 3 stations (Driver / Gunner / Commander): each lethal hit degrades that station's survival
  double surv_sum = 0.0;
  for (int c = 0; c < 3; ++c) {
    surv_sum += std::exp(-0.24 * static_cast<double>(summary_.crew_hits[c]));
  }
  summary_.crew_survival_pct = 100.0 * (surv_sum / 3.0);

  if (cfg_.liner == SpallLinerMaterial::NoneBareSteel) {
    summary_.outcome = "NO SPALL LINER! WIDE 64 DEG SHRAPNEL CONE STRIKES CREW COMPARTMENT";
  } else if (summary_.catch_rate_pct >= 88.0) {
    summary_.outcome = "EXCELLENT PROTECTION! LINER CAUGHT >88% OF SPALL FRAGMENTS (CREW SAFE)";
  } else if (summary_.catch_rate_pct >= 55.0) {
    summary_.outcome = "RUBBER LINER TRAPPED SPALL IN ELASTIC POCKETS & NARROWED CONE!";
  } else {
    summary_.outcome = "THIN LINER PARTIALLY TORN -- INCREASE THICKNESS OR USE KEVLAR/UHMWPE";
  }
  return summary_;
}

SpallLinerMeshData SpallLinerRubber3DSolver::buildRubberLinerMesh() const {
  // Watertight 2-sided 40x40 dynamic hyperelastic rubber/composite spall liner mesh
  // with real open torn holes (omitting torn_ cells!), live Mooney-Rivlin tenting pockets,
  // stress-whitening / strain heatmap coloring & optional z <= 0 cutaway!
  SpallLinerMeshData out{};
  if (cfg_.liner == SpallLinerMaterial::NoneBareSteel) return out;

  const bool cut = cfg_.cutaway_mode;
  const int iz_max = cut ? (kGridN / 2) : (kGridN - 1);
  const int nz = iz_max + 1;
  const double half_s = 0.5 * kPlateSpanM;
  const double dx = kPlateSpanM / static_cast<double>(kGridN - 1);
  const double t_vis = std::clamp(cfg_.liner_thickness_mm * 1e-3 * 1.15, 0.016, 0.068);
  const double lx0 = linerRestX();

  // Base liner material color
  float br = 0.14f, bg = 0.15f, bb = 0.17f;  // Matte charcoal-black EPDM ballistic rubber
  if (cfg_.liner == SpallLinerMaterial::RubberKevlar) {
    br = 0.34f; bg = 0.32f; bb = 0.16f;      // Dark military aramid/rubber composite
  } else if (cfg_.liner == SpallLinerMaterial::UhmwpeDyneema) {
    br = 0.68f; bg = 0.72f; bb = 0.78f;      // Satin pearl-white UHMWPE Dyneema
  }

  auto emitFace = [&](bool is_rear) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int iy = 0; iy < kGridN; ++iy) {
      const double ly = -half_s + static_cast<double>(iy) * dx;
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double lz = -half_s + static_cast<double>(iz) * dx;
        const int idx = iy * kGridN + iz;
        const double ux = u_[idx];
        const double st = std::clamp(strain_[idx] / 1.4, 0.0, 1.0);
        const double x_pos = lx0 + ux + (is_rear ? (+0.5 * t_vis) : (-0.5 * t_vis));
        out.positions.push_back(static_cast<float>(x_pos));
        out.positions.push_back(static_cast<float>(kPlateCenterY + ly));
        out.positions.push_back(static_cast<float>(lz));
        out.normals.push_back(is_rear ? +1.0f : -1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kGridN - 1));
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kGridN - 1));

        // Authentic elastomer stress-whitening + warm tensile strain tint on stretched catching pockets!
        const float sw = static_cast<float>(std::clamp(st, 0.0, 1.0));
        float cr = br, cg = bg, cb = bb;
        if (cfg_.liner == SpallLinerMaterial::BallisticRubber) {
          // Black rubber -> grey stress-whitened stretched pocket -> amber-red near tearing threshold!
          const float w1 = std::min(1.0f, sw * 1.4f);
          const float w2 = std::max(0.0f, (sw - 0.55f) / 0.45f);
          cr = br * (1.0f - w1) + 0.42f * w1;
          cg = bg * (1.0f - w1) + 0.38f * w1;
          cb = bb * (1.0f - w1) + 0.36f * w1;
          cr = cr * (1.0f - w2) + 0.88f * w2;
          cg = cg * (1.0f - w2) + 0.30f * w2;
          cb = cb * (1.0f - w2) + 0.14f * w2;
        } else if (cfg_.liner == SpallLinerMaterial::RubberKevlar) {
          // Olive aramid -> bright golden Kevlar fibers exposed on stretched pockets -> orange tear zone!
          cr = br * (1.0f - sw) + 0.92f * sw;
          cg = bg * (1.0f - sw) + 0.72f * sw;
          cb = bb * (1.0f - sw) + 0.14f * sw;
        } else {
          // Pearl UHMWPE -> crisp cyan-blue high-modulus fiber tension contour!
          cr = br * (1.0f - sw) + 0.22f * sw;
          cg = bg * (1.0f - sw) + 0.68f * sw;
          cb = bb * (1.0f - sw) + 0.95f * sw;
        }
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kGridN - 1; ++iy) {
      for (int iz = 0; iz < iz_max; ++iz) {
        if (torn_[iy * (kGridN - 1) + iz] != 0u) continue;  // Real open torn puncture hole!
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + st_z;
        const std::uint32_t d = c + 1u;
        if (is_rear) {
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        }
      }
    }
  };

  const std::uint32_t front_base = 0u;
  emitFace(false);
  const std::uint32_t rear_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
  emitFace(true);

  // If cutaway_mode == true, stitch solid machined z = 0 cut-plane wall showing rubber thickness & tenting pockets!
  if (cut) {
    const std::uint32_t cb0 = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kGridN; ++iy) {
      const std::uint32_t fi = front_base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      for (std::uint32_t src : {fi, ri}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(out.positions[src * 3u + 2u]);
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kGridN - 1));
        out.uvs.push_back(src == fi ? 0.0f : 0.2f);
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 0u] * 1.25f));
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 1u] * 1.25f));
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 2u] * 1.25f));
      }
    }
    for (int iy = 0; iy < kGridN - 1; ++iy) {
      if (torn_[iy * (kGridN - 1) + std::max(0, iz_max - 1)] != 0u) continue;
      const std::uint32_t a = cb0 + static_cast<std::uint32_t>(iy * 2);
      out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
      out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
    }
  }

  return out;
}

SpallLinerMeshData SpallLinerRubber3DSolver::buildArmorBulkheadMesh() const {
  // Compact solid RHA armor bulkhead (x in [-0.10 .. 0.0]) with rear spall scab crater / central breach!
  SpallLinerMeshData out{};
  constexpr int kNA = 24;
  const bool cut = cfg_.cutaway_mode;
  const int iz_max = cut ? (kNA / 2) : (kNA - 1);
  const int nz = iz_max + 1;
  const double half_s = 0.5 * kPlateSpanM;
  const double dx = kPlateSpanM / static_cast<double>(kNA - 1);
  const bool is_perf = (cfg_.threat != SpallThreatScenario::HeshHopkinsonScab) && summary_.impacted;

  auto emitFace = [&](bool is_rear) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int iy = 0; iy < kNA; ++iy) {
      const double ly = -half_s + static_cast<double>(iy) * dx;
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double lz = -half_s + static_cast<double>(iz) * dx;
        const double r = std::hypot(ly, lz);
        double ux = is_rear ? 0.0 : -0.11;
        float cr = 0.22f, cg = 0.25f, cb = 0.24f;  // Dark olive RHA steel bulkhead
        if (summary_.impacted && is_rear) {
          const double dome = std::exp(-(r * r) / 0.048);
          const double scab = (r < 0.14) ? (-0.024 * (1.0 - r / 0.14)) : 0.0;
          ux += 0.045 * dome + scab;
          const float hot = static_cast<float>(std::exp(-(r * r) / 0.025));
          cr = cr * (1.0f - hot) + 0.85f * hot;
          cg = cg * (1.0f - hot) + 0.42f * hot;
          cb = cb * (1.0f - hot) + 0.18f * hot;
        }
        out.positions.push_back(static_cast<float>(ux));
        out.positions.push_back(static_cast<float>(kPlateCenterY + ly));
        out.positions.push_back(static_cast<float>(lz));
        out.normals.push_back(is_rear ? +1.0f : -1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kNA - 1));
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kNA - 1));
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kNA - 1; ++iy) {
      for (int iz = 0; iz < iz_max; ++iz) {
        const double cy = -half_s + (static_cast<double>(iy) + 0.5) * dx;
        const double cz = -half_s + (static_cast<double>(iz) + 0.5) * dx;
        if (is_perf && std::hypot(cy, cz) < 0.055) continue;  // Central through-bore hole!
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + st_z;
        const std::uint32_t d = c + 1u;
        if (is_rear) {
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        }
      }
    }
  };

  const std::uint32_t fb = 0u;
  emitFace(false);
  const std::uint32_t rb = static_cast<std::uint32_t>(out.positions.size() / 3u);
  emitFace(true);

  if (cut) {
    const std::uint32_t cb0 = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kNA; ++iy) {
      const std::uint32_t fi = fb + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      const std::uint32_t ri = rb + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      for (std::uint32_t src : {fi, ri}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(out.positions[src * 3u + 2u]);
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kNA - 1)); out.uvs.push_back(0.15f);
        out.colors.push_back(0.45f); out.colors.push_back(0.48f); out.colors.push_back(0.52f);
      }
    }
    for (int iy = 0; iy < kNA - 1; ++iy) {
      const double cy = -half_s + (static_cast<double>(iy) + 0.5) * dx;
      if (is_perf && std::abs(cy) < 0.055) continue;
      const std::uint32_t a = cb0 + static_cast<std::uint32_t>(iy * 2);
      out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
      out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
    }
  }
  return out;
}

std::string SpallLinerRubber3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_s\":" << std::setprecision(3) << summary_.sim_time_s << ","
     << std::setprecision(1)
     << "\"liner_name\":\"" << summary_.liner_name << "\","
     << "\"threat_name\":\"" << summary_.threat_name << "\","
     << "\"liner_thickness_mm\":" << summary_.liner_thickness_mm << ","
     << "\"total_fragments\":" << summary_.total_fragments << ","
     << "\"fragments_caught\":" << summary_.fragments_caught << ","
     << "\"fragments_penetrated\":" << summary_.fragments_penetrated << ","
     << "\"catch_rate_pct\":" << summary_.catch_rate_pct << ","
     << "\"bare_cone_half_deg\":" << summary_.bare_cone_half_deg << ","
     << "\"liner_cone_half_deg\":" << summary_.liner_cone_half_deg << ","
     << "\"max_membrane_bulge_mm\":" << summary_.max_membrane_bulge_mm << ","
     << "\"peak_stretch_pct\":" << summary_.peak_stretch_pct << ","
     << "\"ke_absorbed_kj\":" << summary_.ke_absorbed_kj << ","
     << "\"total_spall_ke_kj\":" << summary_.total_spall_ke_kj << ","
     << "\"torn_cells\":" << summary_.torn_cells << ","
     << "\"crew_hits_0\":" << summary_.crew_hits[0] << ","
     << "\"crew_hits_1\":" << summary_.crew_hits[1] << ","
     << "\"crew_hits_2\":" << summary_.crew_hits[2] << ","
     << "\"crew_survival_pct\":" << summary_.crew_survival_pct << ","
     << "\"cutaway_mode\":" << (summary_.cutaway_mode ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string SpallLinerRubber3DSolver::coneJson() const {
  // Returns 8-bin angular distribution of caught vs penetrated fragments for the interactive sidebar chart!
  int caught_bins[8] = {0}, pen_bins[8] = {0};
  for (const auto& f : frags_) {
    const int b = std::clamp(static_cast<int>(f.launch_angle_deg / 5.0), 0, 7);
    if (f.caught_in_liner) caught_bins[b]++;
    else if (f.passed_liner || f.hit_crew || cfg_.liner == SpallLinerMaterial::NoneBareSteel) pen_bins[b]++;
  }
  std::ostringstream os;
  os << "{\"caught\":[";
  for (int i = 0; i < 8; ++i) os << (i ? "," : "") << caught_bins[i];
  os << "],\"pen\":[";
  for (int i = 0; i < 8; ++i) os << (i ? "," : "") << pen_bins[i];
  os << "],\"bare_deg\":" << summary_.bare_cone_half_deg
     << ",\"liner_deg\":" << summary_.liner_cone_half_deg
     << ",\"surv\":" << summary_.crew_survival_pct << "}";
  return os.str();
}

}  // namespace ms

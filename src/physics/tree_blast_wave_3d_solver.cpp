// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/tree_blast_wave_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr double kAmbientP0Kpa = 101.325;
constexpr double kAmbientRho0 = 1.225;
constexpr double kSoundSpeed0 = 340.3;

double clampV(double v, double lo, double hi) noexcept {
  return std::max(lo, std::min(hi, v));
}

double hashDet(int seed) noexcept {
  const double s = std::sin(static_cast<double>(seed) * 12.9898 + 78.233) * 43758.5453;
  return (s - std::floor(s)) * 2.0 - 1.0;
}

}  // namespace

TreeBlastPreset parseTreeBlastPreset(std::string_view name) noexcept {
  if (name == "tnt_500kg" || name == "industrial") return TreeBlastPreset::Tnt500KgIndustrial;
  if (name == "thermobaric_10t" || name == "thermobaric") return TreeBlastPreset::Thermobaric10tFuelAir;
  if (name == "roadside_ied_50kg" || name == "ied") return TreeBlastPreset::RoadsideIed50KgDriveSim;
  return TreeBlastPreset::Airburst1KtMachStem;
}

TreeBlastStandLayout parseTreeBlastStandLayout(std::string_view name) noexcept {
  if (name == "drivesim_boulevard" || name == "boulevard") return TreeBlastStandLayout::DriveSimRoadsideBoulevard;
  if (name == "broadleaf_grove" || name == "broadleaf") return TreeBlastStandLayout::BroadleafOakGrove;
  if (name == "conifer_forest" || name == "conifer") return TreeBlastStandLayout::ConiferSpruceForest;
  return TreeBlastStandLayout::DriveSimMixedForest;
}

const char* treeBlastPresetLabel(TreeBlastPreset p) noexcept {
  switch (p) {
    case TreeBlastPreset::Tnt500KgIndustrial: return "500 kg TNT Industrial Surface Blast";
    case TreeBlastPreset::Thermobaric10tFuelAir: return "10 t TNT-eq Thermobaric Shock & Suction";
    case TreeBlastPreset::Airburst1KtMachStem: return "1 kt Airburst Mach Stem & Thermal Flash";
    case TreeBlastPreset::RoadsideIed50KgDriveSim: return "50 kg C4 DriveSim Roadside Avenue Blast";
  }
  return "Blast Wave";
}

const char* treeBlastStandLayoutLabel(TreeBlastStandLayout l) noexcept {
  switch (l) {
    case TreeBlastStandLayout::DriveSimMixedForest: return "DriveSim High+ Mixed Forest (Broadleaf + Conifer + Shrub)";
    case TreeBlastStandLayout::DriveSimRoadsideBoulevard: return "DriveSim High+ German Boulevard (Road + Avenue Trees)";
    case TreeBlastStandLayout::BroadleafOakGrove: return "DriveSim High+ Broadleaf Grove (ph_tree_broadleaf_lod0)";
    case TreeBlastStandLayout::ConiferSpruceForest: return "DriveSim High+ Conifer Forest (ph_tree_conifer_lod0)";
  }
  return "DriveSim Forest";
}

TreeBlastWave3DSolver::SpeciesProps TreeBlastWave3DSolver::speciesProps(TreeSpeciesKind k) noexcept {
  switch (k) {
    case TreeSpeciesKind::Broadleaf:
      // Green European Oak / Linden (Quercus robur / Tilia): strong fibrous wood, dense broad canopy
      return {10.5, 68.0, 820.0, 0.88, -0.44, 34.0};
    case TreeSpeciesKind::Conifer:
      // Green Norway Spruce / Silver Fir (Picea abies): slender conical crown, lower MOR (snaps more readily!)
      return {9.2, 50.0, 640.0, 0.78, -0.38, 42.0};
    case TreeSpeciesKind::Shrub:
      // Dense roadside hedge shrub: flexible thin multi-stem branches, intense whipping & leaf-stripping
      return {4.8, 38.0, 700.0, 0.95, -0.52, 28.0};
  }
  return {10.0, 62.0, 760.0, 0.85, -0.44, 36.0};
}

double TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(double w_tnt_kg, double r_m,
                                                               double hob_m) noexcept {
  const double w = clampV(w_tnt_kg, 1.0, 1.0e8);
  const double r_slant = std::max(1.5, std::hypot(r_m, hob_m));
  // Hemispherical ground reflection factor: 1.8x for surface burst, Mach-stem boost up to 1.65x for airburst!
  const double refl = (hob_m < 1.5) ? 1.80 : (1.15 + 0.55 * std::exp(-std::pow(hob_m / std::max(6.0, r_m), 2.0)));
  const double w_eff = w * refl;
  const double z = r_slant / std::cbrt(w_eff);
  const double num = 808.0 * (1.0 + (z / 4.5) * (z / 4.5));
  const double den = std::sqrt(1.0 + (z / 0.048) * (z / 0.048)) *
                     std::sqrt(1.0 + (z / 0.32) * (z / 0.32)) *
                     std::sqrt(1.0 + (z / 1.35) * (z / 1.35));
  return kAmbientP0Kpa * (num / std::max(1.0e-6, den));
}

double TreeBlastWave3DSolver::analyticalRankineDynamicPressureKpa(double p_so_kpa) noexcept {
  const double p = std::max(0.0, p_so_kpa);
  return 2.5 * (p * p) / std::max(1.0, 7.0 * kAmbientP0Kpa + p);
}

double TreeBlastWave3DSolver::analyticalTimberMorMomentKnm(double diam_m, double mor_mpa) noexcept {
  const double d = std::max(0.02, diam_m);
  // Circular cross-section elastic/rupture section modulus W = pi * d^3 / 32 -> M_mor (kN*m)
  return (kPi / 32.0) * d * d * d * (mor_mpa * 1000.0);
}

TreeBlastWave3DSolver::TreeBlastWave3DSolver(const TreeBlastWaveConfig& cfg) : cfg_(cfg) {
  configure(cfg);
}

void TreeBlastWave3DSolver::configure(const TreeBlastWaveConfig& cfg) {
  cfg_ = cfg;
  // Apply sensible default yield/HOB per preset if caller left zero/negative values
  cfg_.tnt_yield_kg = clampV(cfg_.tnt_yield_kg, 10.0, 1.0e6);
  cfg_.height_of_burst_m = clampV(cfg_.height_of_burst_m, 0.0, 45.0);
  cfg_.soil_firmness = clampV(cfg_.soil_firmness, 0.15, 1.0);
  buildForestStand();
  detonateAt(cfg_.blast_x, cfg_.blast_z);
}

void TreeBlastWave3DSolver::setLiveParams(double tnt_yield_kg, double hob_m, double soil_firmness) {
  cfg_.tnt_yield_kg = clampV(tnt_yield_kg, 10.0, 1.0e6);
  cfg_.height_of_burst_m = clampV(hob_m, 0.0, 45.0);
  cfg_.soil_firmness = clampV(soil_firmness, 0.15, 1.0);
}

void TreeBlastWave3DSolver::reset() {
  buildForestStand();
  detonateAt(cfg_.blast_x, cfg_.blast_z);
}

void TreeBlastWave3DSolver::armIntactForest() {
  buildForestStand();
  detonated_ = false;
  shock_radius_m_ = 0.8;
  shock_speed_ms_ = kSoundSpeed0;
  prepareBlastWaveParameters();
  summary_ = {};
  summary_.total_trees = static_cast<int>(trees_.size());
  summary_.intact_trees = summary_.total_trees;
  summary_.avg_leaf_retention_pct = 100.0;
  summary_.status_label = "FOREST STAND ARMED — CLICK GROUND OR DETONATE";
}

void TreeBlastWave3DSolver::buildForestStand() {
  trees_.clear();
  branches_.clear();
  particles_.clear();
  sim_time_s_ = 0.0;
  blast_age_s_ = 0.0;
  peak_wind_seen_ = 0.0;
  min_suction_seen_ = 0.0;
  peak_p_seen_ = 0.0;
  total_leaves_torn_ = 0;

  auto pushTree = [&](TreeSpeciesKind sp, double x, double z, double h, double d, double cr, double yaw) {
    BlastTreeInstance3D tr{};
    tr.id = static_cast<int>(trees_.size());
    tr.species = sp;
    tr.x = x;
    tr.z = z;
    tr.height_m = h;
    tr.trunk_diam_m = d;
    tr.crown_radius_m = cr;
    tr.yaw_rad = yaw;
    tr.snap_height_norm = (sp == TreeSpeciesKind::Conifer)
                              ? (0.26 + 0.10 * std::abs(hashDet(tr.id * 17 + 3)))
                              : (0.28 + 0.10 * std::abs(hashDet(tr.id * 23 + 7)));
    trees_.push_back(tr);
  };

  if (cfg_.layout == TreeBlastStandLayout::DriveSimRoadsideBoulevard) {
    // 2-lane German DriveSim asphalt avenue along X (road z in [-4.5, +4.5]), trees & hedges framing BOTH sidewalks!
    const double xs[8] = {-14.5, -7.5, -0.5, 6.5, 14.5, 22.5, 31.0, 40.0};
    for (int i = 0; i < 8; ++i) {
      const double jx = 0.65 * hashDet(i * 19 + 5);
      const TreeSpeciesKind sp_l = (i % 3 == 1) ? TreeSpeciesKind::Conifer : TreeSpeciesKind::Broadleaf;
      const TreeSpeciesKind sp_r = (i % 3 == 2) ? TreeSpeciesKind::Conifer : TreeSpeciesKind::Broadleaf;
      pushTree(sp_l, xs[i] + jx, -8.2 - 0.6 * std::abs(hashDet(i * 7)),
               (sp_l == TreeSpeciesKind::Conifer ? 12.6 : 10.4) + 1.1 * hashDet(i * 11),
               (sp_l == TreeSpeciesKind::Conifer ? 0.44 : 0.50), 3.3, static_cast<double>(i) * 1.37);
      pushTree(sp_r, xs[i] - jx, 8.2 + 0.6 * std::abs(hashDet(i * 13)),
               (sp_r == TreeSpeciesKind::Conifer ? 12.8 : 10.2) + 1.1 * hashDet(i * 29),
               (sp_r == TreeSpeciesKind::Conifer ? 0.44 : 0.49), 3.2, static_cast<double>(i) * 2.11 + 0.6);
    }
    // 6 DriveSim High+ roadside shrubs between avenue trees!
    const double sxs[6] = {-11.0, -4.0, 3.0, 10.5, 18.5, 27.0};
    for (int i = 0; i < 6; ++i) {
      const double sz = (i % 2 == 0) ? -6.6 : 6.6;
      pushTree(TreeSpeciesKind::Shrub, sxs[i], sz, 2.5 + 0.4 * std::abs(hashDet(i * 31)),
               0.11, 1.55, static_cast<double>(i) * 0.9);
    }
  } else {
    // Natural graded forest test stand stretching from near-field (-15 m) -> mid-field (+6 m) -> far-field (+38 m)!
    struct Spot { double x, z, h_mul; int pref_kind; };
    const Spot spots[16] = {
        {-15.5, -5.2, 0.96, 0}, {-14.2,  4.8, 1.04, 1}, {-10.0, -11.5, 1.02, 1}, {-9.2,   0.4, 0.98, 0},
        { -6.5, 10.8, 1.06, 0}, { -2.4, -6.2, 1.08, 1}, { -0.8,  5.5, 0.95, 0}, {  3.8, -14.0, 1.05, 0},
        {  5.4, -0.6, 1.10, 1}, {  8.2, 11.4, 1.00, 1}, { 13.0, -7.2, 1.04, 0}, { 15.2,  4.6, 1.08, 1},
        { 21.5, -12.5, 0.98, 1},{ 23.0,  0.8, 1.06, 0}, { 30.5, -6.5, 1.02, 1}, { 33.0,  8.5, 1.05, 0},
    };
    for (int i = 0; i < 16; ++i) {
      TreeSpeciesKind sp = (spots[i].pref_kind == 1) ? TreeSpeciesKind::Conifer : TreeSpeciesKind::Broadleaf;
      if (cfg_.layout == TreeBlastStandLayout::BroadleafOakGrove) sp = TreeSpeciesKind::Broadleaf;
      else if (cfg_.layout == TreeBlastStandLayout::ConiferSpruceForest) sp = TreeSpeciesKind::Conifer;
      const double base_h = (sp == TreeSpeciesKind::Conifer) ? 13.0 : 10.6;
      const double base_d = (sp == TreeSpeciesKind::Conifer) ? 0.45 : 0.52;
      pushTree(sp, spots[i].x, spots[i].z, base_h * spots[i].h_mul, base_d * spots[i].h_mul,
               (sp == TreeSpeciesKind::Conifer ? 2.85 : 3.45) * spots[i].h_mul,
               static_cast<double>(i) * 1.6180339);
    }
    // 6 DriveSim High+ undergrowth shrubs across the forest floor
    const double shrubs[6][2] = {{-13.2, -0.8}, {-5.0, -2.0}, {1.8, 1.6}, {10.5, -3.4}, {18.5, 7.2}, {26.5, -1.5}};
    for (int i = 0; i < 6; ++i) {
      pushTree(TreeSpeciesKind::Shrub, shrubs[i][0], shrubs[i][1],
               2.4 + 0.5 * std::abs(hashDet(i * 41)), 0.11, 1.6, static_cast<double>(i) * 1.2);
    }
  }
}

void TreeBlastWave3DSolver::prepareBlastWaveParameters() {
  for (auto& tr : trees_) {
    const double dx = tr.x - cfg_.blast_x;
    const double dz = tr.z - cfg_.blast_z;
    const double dist = std::max(2.0, std::hypot(dx, dz));
    tr.dist_m = dist;
    tr.blast_dir_x = dx / dist;
    tr.blast_dir_z = dz / dist;
    tr.shock_hit = false;
    tr.thermal_smoke_emitted = false;
    double p_kpa = 0.0, q_kpa = 0.0, u_ms = 0.0, t_arr = 0.05, t_pos = 0.35;
    sampleBlastFieldAt(dist, 0.0, p_kpa, q_kpa, u_ms, t_arr, t_pos);
    tr.arrival_time_s = t_arr;
    tr.peak_overpressure_kpa = analyticalKingeryOverpressureKpa(cfg_.tnt_yield_kg, dist, cfg_.height_of_burst_m);
    const double q_pk = analyticalRankineDynamicPressureKpa(tr.peak_overpressure_kpa);
    const double rho_s = kAmbientRho0 * (6.0 * tr.peak_overpressure_kpa + 7.0 * kAmbientP0Kpa) /
                         std::max(1.0, tr.peak_overpressure_kpa + 7.0 * kAmbientP0Kpa);
    tr.peak_wind_ms = std::sqrt(std::max(0.0, 2.0 * (q_pk * 1000.0) / std::max(0.5, rho_s)));
  }
}

void TreeBlastWave3DSolver::detonateAt(double x, double z) {
  cfg_.blast_x = clampV(x, -45.0, 45.0);
  cfg_.blast_z = clampV(z, -28.0, 28.0);
  detonated_ = true;
  blast_age_s_ = 0.0;
  shock_radius_m_ = 1.2;
  const double p0 = analyticalKingeryOverpressureKpa(cfg_.tnt_yield_kg, 2.5, cfg_.height_of_burst_m);
  shock_speed_ms_ = kSoundSpeed0 * std::sqrt(1.0 + 6.0 * p0 / (7.0 * kAmbientP0Kpa));
  prepareBlastWaveParameters();

  // Initial detonation fireball embers & central blast dirt ejection!
  const double fire_y = std::max(1.5, cfg_.height_of_burst_m * 0.45);
  spawnDustSmokeBurst(cfg_.blast_x, fire_y, cfg_.blast_z, 0.0, 14.0, 0.0, 2.4, 3.8, 3, 28);
  spawnDustSmokeBurst(cfg_.blast_x, 0.8, cfg_.blast_z, 0.0, 9.5, 0.0, 2.2, 4.2, 2, 32);
}

void TreeBlastWave3DSolver::sampleBlastFieldAt(double r_m, double t_blast_s,
                                               double& out_p_kpa, double& out_q_kpa, double& out_wind_ms,
                                               double& out_t_arr, double& out_t_pos) const noexcept {
  const double p_pk = analyticalKingeryOverpressureKpa(cfg_.tnt_yield_kg, r_m, cfg_.height_of_burst_m);
  const double u_shock_avg = kSoundSpeed0 * std::sqrt(1.0 + 3.2 * p_pk / (7.0 * kAmbientP0Kpa));
  // High-speed blast cinematography propagation scale (~40-65 m/s visual sweep across the 70 m forest stand)
  // so every viewer clearly watches the translucent Mach shock wall bend, strip & snap trees progressively!
  const double vis_wave_speed = clampV(u_shock_avg * 0.11, 34.0, 68.0);
  const double t_arr = std::max(0.05, (r_m - 1.2) / vis_wave_speed);
  const double z = std::max(0.4, r_m / std::cbrt(std::max(10.0, cfg_.tnt_yield_kg)));
  double t_pos = clampV(0.065 * std::cbrt(cfg_.tnt_yield_kg) * (0.65 + 0.10 * z), 0.45, 1.35);
  if (cfg_.preset == TreeBlastPreset::Thermobaric10tFuelAir) t_pos *= 1.35;
  const double t_neg = t_pos * ((cfg_.preset == TreeBlastPreset::Thermobaric10tFuelAir) ? 2.1 : 1.75);

  out_t_arr = t_arr;
  out_t_pos = t_pos;
  out_p_kpa = 0.0;
  out_q_kpa = 0.0;
  out_wind_ms = 0.0;

  if (t_blast_s < t_arr) return;

  const double tau = t_blast_s - t_arr;
  const double q_pk = analyticalRankineDynamicPressureKpa(p_pk);
  const double rho_s = kAmbientRho0 * (6.0 * p_pk + 7.0 * kAmbientP0Kpa) /
                       std::max(1.0, p_pk + 7.0 * kAmbientP0Kpa);
  const double u_pk = std::sqrt(std::max(0.0, 2.0 * (q_pk * 1000.0) / std::max(0.5, rho_s)));
  const double decay_b = clampV(0.65 + 0.015 * p_pk, 0.75, 2.4);

  if (tau <= t_pos) {
    // Friedlander Positive Overpressure & Outward Supersonic Wind Phase!
    const double s = tau / t_pos;
    const double env_p = (1.0 - s) * std::exp(-decay_b * s);
    const double env_u = (1.0 - s) * std::exp(-(decay_b * 0.85) * s);
    out_p_kpa = p_pk * env_p;
    out_q_kpa = q_pk * env_u * env_u;
    out_wind_ms = u_pk * env_u;
  } else if (tau <= t_pos + t_neg) {
    // Authentic Negative Suction / Underpressure Rebound Phase (pulls trees & torn leaves BACK toward fireball!)
    const double s_neg = (tau - t_pos) / t_neg;
    const double env_neg = std::sin(s_neg * kPi) * std::exp(-0.55 * s_neg);
    const double neg_mult = (cfg_.preset == TreeBlastPreset::Thermobaric10tFuelAir) ? 0.44 : 0.34;
    out_p_kpa = -std::min(28.0, p_pk * 0.16) * env_neg;
    out_wind_ms = -u_pk * neg_mult * env_neg;
    out_q_kpa = 0.5 * kAmbientRho0 * out_wind_ms * out_wind_ms * 0.001;
  }
}

void TreeBlastWave3DSolver::spawnLeafBurst(const BlastTreeInstance3D& tr, double wind_ms, int count) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 960) particles_.erase(particles_.begin());
    const int sd = tr.id * 97 + k * 31 + static_cast<int>(sim_time_s_ * 140.0) + total_leaves_torn_;
    ++total_leaves_torn_;
    TreeBlastParticle3D p{};
    const double frac_h = (tr.species == TreeSpeciesKind::Shrub)
                              ? (0.22 + 0.68 * std::abs(hashDet(sd + 1)))
                              : (0.38 + 0.56 * std::abs(hashDet(sd + 1)));
    const double bend_eff = clampV(tr.bend_rad + tr.uproot_rad, -1.45, 1.45);
    const double bend_off = std::sin(bend_eff) * tr.height_m * frac_h * 0.80;
    const double ang = hashDet(sd + 3) * kPi;
    const double rad = tr.crown_radius_m * (0.20 + 0.78 * std::abs(hashDet(sd + 5)));
    // Spawn torn leaf streams biased slightly leeward so crisp ribbons peel visibly off every crown!
    p.x = tr.x + tr.blast_dir_x * (bend_off + 0.55 * rad) + std::cos(ang) * rad;
    p.y = std::max(0.4, tr.height_m * frac_h * std::max(0.18, std::cos(bend_eff)) + 0.6 * hashDet(sd + 9));
    p.z = tr.z + tr.blast_dir_z * (bend_off + 0.55 * rad) + std::sin(ang) * rad;
    const double v_carry = clampV(wind_ms * 0.28, -28.0, 44.0);
    // Perpendicular wind-vortex swirl so leaf ribbons curl realistically through the blast wake!
    const double swirl = 5.5 * hashDet(sd + 11);
    p.vx = tr.blast_dir_x * v_carry - tr.blast_dir_z * swirl;
    p.vy = 1.4 + 5.8 * std::abs(hashDet(sd + 13)) + 2.2 * hashDet(sd + 15);
    p.vz = tr.blast_dir_z * v_carry + tr.blast_dir_x * swirl;
    p.rx = hashDet(sd + 19) * kPi;
    p.ry = hashDet(sd + 23) * kPi;
    p.rz = hashDet(sd + 29) * kPi;
    p.wx = 11.5 * hashDet(sd + 31);
    p.wy = 13.0 * hashDet(sd + 37);
    p.wz = 10.5 * hashDet(sd + 41);
    p.scale = 0.28 + 0.26 * std::abs(hashDet(sd + 43));
    p.max_age_s = 3.8 + 2.2 * std::abs(hashDet(sd + 47));
    p.scorch = tr.scorch;
    p.kind = 0;  // Torn foliage leaf cluster
    particles_.push_back(p);
  }
}

void TreeBlastWave3DSolver::spawnTornBranch(const BlastTreeInstance3D& tr, double wind_ms, int count) {
  for (int k = 0; k < count; ++k) {
    if (branches_.size() >= 64) branches_.erase(branches_.begin());
    const int sd = tr.id * 163 + k * 47 + static_cast<int>(sim_time_s_ * 120.0) + tr.branches_lost * 13;
    BlastBranchChunk3D br{};
    const double frac_h = (tr.species == TreeSpeciesKind::Conifer)
                              ? (0.34 + 0.50 * std::abs(hashDet(sd + 1)))
                              : (0.46 + 0.40 * std::abs(hashDet(sd + 1)));
    const double bend_eff = clampV(tr.bend_rad + tr.uproot_rad, -1.42, 1.42);
    const double bend_off = std::sin(bend_eff) * tr.height_m * frac_h * 0.78;
    const double side = hashDet(sd + 3) * tr.crown_radius_m * 0.72;
    br.x = tr.x + tr.blast_dir_x * (bend_off + 0.45) - tr.blast_dir_z * side;
    br.y = std::max(1.2, tr.height_m * frac_h * std::max(0.22, std::cos(bend_eff)));
    br.z = tr.z + tr.blast_dir_z * (bend_off + 0.45) + tr.blast_dir_x * side;

    // Realistic heavy timber bough ballistic launch (zero synthetic upward fountain!)
    const double v_br = clampV(wind_ms * 0.12 + 3.0, -16.0, 18.0);
    const double lat_v = 3.2 * hashDet(sd + 7);
    br.vx = tr.blast_dir_x * v_br - tr.blast_dir_z * lat_v;
    br.vy = 0.4 + 1.5 * std::abs(hashDet(sd + 11));
    br.vz = tr.blast_dir_z * v_br + tr.blast_dir_x * lat_v;
    br.rx = hashDet(sd + 13) * kPi;
    br.ry = hashDet(sd + 17) * kPi;
    br.rz = hashDet(sd + 19) * kPi;
    br.wx = 4.8 * hashDet(sd + 23);
    br.wy = 5.4 * hashDet(sd + 29);
    br.wz = 4.6 * hashDet(sd + 31);
    br.length_m = 1.65 + 1.55 * std::abs(hashDet(sd + 37));
    br.radius_m = 0.065 + 0.055 * std::abs(hashDet(sd + 41));
    br.leaf_frac = clampV(tr.leaf_keep * (0.55 + 0.45 * std::abs(hashDet(sd + 43))), 0.15, 1.0);
    br.scorch = tr.scorch;
    br.species = tr.species;
    branches_.push_back(br);

    // Every torn branch rips off a trailing spray of leaves, pale sapwood splinters & outer bark shards at the collar!
    spawnLeafBurst(tr, wind_ms, 5);
    spawnSplinterBurst(tr, br.y, wind_ms, 3);
    spawnBarkBurst(tr, br.y, wind_ms, 2);
  }
}

void TreeBlastWave3DSolver::spawnSplinterBurst(const BlastTreeInstance3D& tr, double snap_y,
                                               double wind_ms, int count) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 960) particles_.erase(particles_.begin());
    const int sd = tr.id * 131 + k * 43 + static_cast<int>(sim_time_s_ * 100.0);
    TreeBlastParticle3D p{};
    p.x = tr.x + 0.38 * hashDet(sd + 1);
    p.y = std::max(0.55, snap_y + 0.55 * hashDet(sd + 3));
    p.z = tr.z + 0.38 * hashDet(sd + 5);
    const double v_sp = clampV(wind_ms * 0.18 + 3.5, 3.5, 26.0);
    p.vx = tr.blast_dir_x * v_sp + 4.5 * hashDet(sd + 7);
    p.vy = 0.6 + 1.9 * std::abs(hashDet(sd + 11));
    p.vz = tr.blast_dir_z * v_sp + 4.5 * hashDet(sd + 13);
    p.rx = hashDet(sd + 17) * kPi;
    p.ry = hashDet(sd + 19) * kPi;
    p.rz = hashDet(sd + 23) * kPi;
    p.wx = 8.5 * hashDet(sd + 29);
    p.wy = 9.5 * hashDet(sd + 31);
    p.wz = 8.0 * hashDet(sd + 37);
    p.scale = 0.42 + 0.58 * std::abs(hashDet(sd + 41));
    p.max_age_s = 5.0;
    p.scorch = tr.scorch;
    p.kind = 1;  // Pale fibrous sapwood splinter
    particles_.push_back(p);
  }
}

void TreeBlastWave3DSolver::spawnBarkBurst(const BlastTreeInstance3D& tr, double y_m,
                                           double wind_ms, int count) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 960) particles_.erase(particles_.begin());
    const int sd = tr.id * 197 + k * 59 + static_cast<int>(sim_time_s_ * 130.0);
    TreeBlastParticle3D p{};
    const double ang = hashDet(sd + 1) * kPi;
    const double rad = tr.trunk_diam_m * 0.65;
    p.x = tr.x + std::cos(ang) * rad + tr.blast_dir_x * 0.25;
    p.y = std::max(0.45, y_m + 0.85 * hashDet(sd + 3));
    p.z = tr.z + std::sin(ang) * rad + tr.blast_dir_z * 0.25;
    const double v_bk = clampV(wind_ms * 0.20 + 3.2, 3.0, 24.0);
    p.vx = tr.blast_dir_x * v_bk + 4.2 * hashDet(sd + 7);
    p.vy = 0.5 + 1.6 * std::abs(hashDet(sd + 11));
    p.vz = tr.blast_dir_z * v_bk + 4.2 * hashDet(sd + 13);
    p.rx = hashDet(sd + 17) * kPi;
    p.ry = hashDet(sd + 19) * kPi;
    p.rz = hashDet(sd + 23) * kPi;
    p.wx = 10.5 * hashDet(sd + 29);
    p.wy = 12.0 * hashDet(sd + 31);
    p.wz = 9.5 * hashDet(sd + 37);
    p.scale = 0.48 + 0.52 * std::abs(hashDet(sd + 41));
    p.max_age_s = 5.2;
    p.scorch = tr.scorch;
    p.kind = 4;  // Dark curved outer bark slab / ripped phloem shard
    particles_.push_back(p);
  }
}

void TreeBlastWave3DSolver::spawnDustSmokeBurst(double x, double y, double z,
                                                double vx, double vy, double vz,
                                                double scale, double life_s, int kind, int count) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 960) particles_.erase(particles_.begin());
    const int sd = static_cast<int>(particles_.size()) * 29 + k * 53 + static_cast<int>(sim_time_s_ * 100.0);
    TreeBlastParticle3D p{};
    p.x = x + 1.6 * hashDet(sd + 1);
    p.y = std::max(0.25, y + 0.9 * std::abs(hashDet(sd + 3)));
    p.z = z + 1.6 * hashDet(sd + 5);
    p.vx = vx + 4.8 * hashDet(sd + 7);
    p.vy = vy + 3.2 * std::abs(hashDet(sd + 11));
    p.vz = vz + 4.8 * hashDet(sd + 13);
    p.scale = scale * (0.72 + 0.56 * std::abs(hashDet(sd + 17)));
    p.max_age_s = life_s * (0.78 + 0.44 * std::abs(hashDet(sd + 19)));
    p.kind = kind;
    particles_.push_back(p);
  }
}

TreeBlastWaveSummary TreeBlastWave3DSolver::step(double dt_s) {
  const double dt_frame = clampV(dt_s, 0.001, 0.04);
  const int substeps = 8;
  const double dt = dt_frame / static_cast<double>(substeps);

  sim_time_s_ += dt_frame;
  if (detonated_) {
    blast_age_s_ += dt_frame;
    // Advance hemispherical Mach shock front strictly synchronized with sampleBlastFieldAt()!
    const double p_front = analyticalKingeryOverpressureKpa(cfg_.tnt_yield_kg, shock_radius_m_, cfg_.height_of_burst_m);
    const double u_phys = kSoundSpeed0 * std::sqrt(1.0 + 6.0 * p_front / (7.0 * kAmbientP0Kpa));
    shock_speed_ms_ = u_phys;
    const double u_vis = clampV(kSoundSpeed0 * std::sqrt(1.0 + 3.2 * p_front / (7.0 * kAmbientP0Kpa)) * 0.11, 34.0, 68.0);
    shock_radius_m_ += u_vis * dt_frame;

    // Emit dense Mach-stem ground dust skirt wave right behind the expanding translucent shock shell!
    if (shock_radius_m_ < 78.0 &&
        static_cast<int>(blast_age_s_ * 22.0) != static_cast<int>((blast_age_s_ - dt_frame) * 22.0)) {
      for (int a = 0; a < 5; ++a) {
        const double ang = -1.05 + 0.52 * static_cast<double>(a) + 0.20 * hashDet(static_cast<int>(sim_time_s_ * 90.0) + a * 17);
        const double px = cfg_.blast_x + std::cos(ang) * std::max(2.0, shock_radius_m_ - 1.5);
        const double pz = cfg_.blast_z + std::sin(ang) * std::max(2.0, shock_radius_m_ - 1.5);
        spawnDustSmokeBurst(px, 0.9, pz, std::cos(ang) * 14.0, 2.8, std::sin(ang) * 14.0, 2.2, 3.2, 2, 1);
      }
    }
    // Rising convective mushroom stem smoke + glowing embers at ground zero!
    if (blast_age_s_ < 4.5 &&
        static_cast<int>(blast_age_s_ * 12.0) != static_cast<int>((blast_age_s_ - dt_frame) * 12.0)) {
      const double stem_y = std::max(1.5, cfg_.height_of_burst_m * 0.35) + blast_age_s_ * 4.8;
      spawnDustSmokeBurst(cfg_.blast_x, stem_y, cfg_.blast_z, 0.0, 6.2, 0.0, 3.2 + blast_age_s_ * 0.65, 4.4, 2, 3);
      if (blast_age_s_ < 1.8) {
        spawnDustSmokeBurst(cfg_.blast_x, stem_y * 0.75, cfg_.blast_z, 0.0, 9.0, 0.0, 2.4, 2.2, 3, 2);
      }
    }
  }

  const bool has_thermal_flash = (cfg_.preset == TreeBlastPreset::Airburst1KtMachStem ||
                                  cfg_.preset == TreeBlastPreset::Thermobaric10tFuelAir ||
                                  cfg_.tnt_yield_kg >= 5000.0);

  // 1. Substep biomechanical 2-mode cantilever + defoliation + fracture for every DriveSim High+ tree!
  for (int sub = 0; sub < substeps; ++sub) {
    const double t_sub = blast_age_s_ - dt_frame + static_cast<double>(sub + 1) * dt;
    for (auto& tr : trees_) {
      const auto sp = speciesProps(tr.species);
      double p_kpa = 0.0, q_kpa = 0.0, wind_ms = 0.0, t_arr = 0.05, t_pos = 0.35;
      if (detonated_) {
        sampleBlastFieldAt(tr.dist_m, t_sub, p_kpa, q_kpa, wind_ms, t_arr, t_pos);
      }
      tr.cur_overpressure_kpa = p_kpa;
      tr.cur_wind_ms = wind_ms;
      peak_p_seen_ = std::max(peak_p_seen_, p_kpa);
      peak_wind_seen_ = std::max(peak_wind_seen_, wind_ms);
      min_suction_seen_ = std::min(min_suction_seen_, wind_ms);

      // Pre-shock thermal radiation flash scorching & white canopy pyrolysis smoke wisps!
      if (detonated_ && has_thermal_flash && t_sub > 0.02 && t_sub < t_arr + 0.25) {
        const double q_th = (cfg_.tnt_yield_kg * 12.0) / std::max(80.0, tr.dist_m * tr.dist_m);
        const double sc_target = clampV(q_th * 0.28, 0.0, 0.92);
        tr.scorch = std::max(tr.scorch, tr.scorch + (sc_target - tr.scorch) * clampV(dt * 9.0, 0.0, 1.0));
        if (!tr.thermal_smoke_emitted && tr.scorch > 0.22 && sub == 0) {
          tr.thermal_smoke_emitted = true;
          spawnDustSmokeBurst(tr.x, tr.height_m * 0.65, tr.z,
                              tr.blast_dir_x * 1.5, 4.2, tr.blast_dir_z * 1.5, 1.35, 2.2, 2, 4);
        }
      }

      if (detonated_ && t_sub >= t_arr && !tr.shock_hit) {
        tr.shock_hit = true;
      }

      // Aerodynamic Drag Torque with realistic Vogel Streamlining (branches flag parallel to hurricane blast!)
      const double u_abs = std::abs(wind_ms);
      const double vogel = (u_abs > 10.0) ? std::pow(u_abs / 10.0, sp.vogel_exp - 0.14) : 1.0;
      const double cd_eff = sp.cd0 * 0.52 * clampV(vogel, 0.14, 0.85);
      // Canopy frontal area shrinks dynamically as leaves strip off the branches (bare trunk keeps ~20% area!)
      const double a_crown = (kPi * tr.crown_radius_m * tr.crown_radius_m) * (0.20 + 0.80 * tr.leaf_keep);
      const double q_dyn_pa = 0.5 * kAmbientRho0 * wind_ms * u_abs;
      // Blast drag + modest trunk diffraction (so near-field snaps, mid-field whips 45-68 deg & far-field sways!)
      const double f_drag_n = cd_eff * a_crown * q_dyn_pa + (p_kpa * 1000.0) * (tr.trunk_diam_m * tr.height_m * 0.042);
      const double lever_m = tr.height_m * 0.58;
      const double m_wind_nm = f_drag_n * lever_m;

      // Progressive Canopy Defoliation (graded leaf-stripping: dense ribbons peeling off every whipped crown!)
      const double tear_u = sp.leaf_tear_wind_ms * 1.15;
      if (u_abs > tear_u && tr.leaf_keep > 0.06) {
        const double excess = (u_abs - tear_u) / 72.0;
        const double strip_rate = clampV(excess * 1.45, 0.0, 3.6);
        const double old_keep = tr.leaf_keep;
        tr.leaf_keep = std::max(0.06, tr.leaf_keep - strip_rate * dt);
        if (sub == 0 && (old_keep - tr.leaf_keep) > 0.0018) {
          const int n_leaves = std::max(3, std::min(14, static_cast<int>((old_keep - tr.leaf_keep) * 620.0)));
          spawnLeafBurst(tr, wind_ms, n_leaves);
        }
      }

      // Progressive Primary & Secondary Branch Shearing (Bark_branches tear off at branch-collar MOR!)
      const double branch_tear_u = (tr.species == TreeSpeciesKind::Conifer) ? 48.0 : 56.0;
      if (tr.species != TreeSpeciesKind::Shrub && u_abs > branch_tear_u && tr.branch_keep > 0.16) {
        const double br_excess = (u_abs - branch_tear_u) / 95.0;
        const double br_rate = clampV(br_excess * 1.15, 0.0, 2.6);
        const double prev_br = tr.branch_keep;
        tr.branch_keep = std::max(0.16, tr.branch_keep - br_rate * dt);
        // Losing a branch also removes its attached canopy foliage fraction!
        tr.leaf_keep = std::min(tr.leaf_keep, clampV(tr.branch_keep * 0.96, 0.06, 1.0));
        const int target_lost = static_cast<int>(std::floor((1.0 - tr.branch_keep) * 8.0));
        if (sub == 0 && target_lost > tr.branches_lost && (prev_br - tr.branch_keep) > 0.0) {
          const int n_new = std::min(3, target_lost - tr.branches_lost);
          tr.branches_lost += n_new;
          spawnTornBranch(tr, wind_ms, n_new);
        }
      }

      // High-frequency aerodynamic turbulence flutter across leaves & twigs
      const double flut_target = clampV(u_abs / 65.0, 0.0, 1.6);
      tr.flutter_amp += (flut_target - tr.flutter_amp) * clampV(dt * 12.0, 0.0, 1.0);

      // Trunk Cantilever Structural Properties (I = pi/64 * d^4, k_rot = 3*E*I / H)
      const double i_sec = (kPi / 64.0) * std::pow(tr.trunk_diam_m, 4.0);
      const double e_pa = sp.e_gpa * 1.0e9;
      const double k_rot = std::max(1.2e4, (2.6 * e_pa * i_sec) / std::max(1.5, tr.height_m));
      const double m_tree_kg = std::max(45.0, sp.rho_wood * (kPi * 0.25 * tr.trunk_diam_m * tr.trunk_diam_m * tr.height_m * 0.65) +
                                               a_crown * 18.0);
      const double j_rot = std::max(120.0, m_tree_kg * tr.height_m * tr.height_m * 0.28);
      const double omega_1 = std::sqrt(k_rot / j_rot);
      const double c_rot = 2.0 * 0.16 * omega_1 * j_rot;  // 16% aerodynamic+structural damping

      // Mode 1: Standing Trunk Flexure (or Stump Recoil after snap!)
      if (tr.failure == TreeFailureState::Intact || tr.failure == TreeFailureState::WhippedPlasticLean) {
        const double m_restore = k_rot * (tr.bend_rad - tr.plastic_lean_rad);
        const double alpha_1 = (m_wind_nm - m_restore - c_rot * tr.bend_vel) / j_rot;
        tr.bend_vel += alpha_1 * dt;
        tr.bend_rad = clampV(tr.bend_rad + tr.bend_vel * dt, -1.30, 1.38);

        // Mode 2: Independent Upper Crown S-Curve Whiplash lagging Mode 1!
        const double omega_2 = omega_1 * 2.35;
        const double target_whip = clampV(wind_ms * 0.0085, -0.75, 0.95) - tr.bend_vel * 0.18;
        const double alpha_2 = omega_2 * omega_2 * (target_whip - tr.crown_whip_rad) -
                               2.0 * 0.22 * omega_2 * tr.crown_whip_vel;
        tr.crown_whip_vel += alpha_2 * dt;
        tr.crown_whip_rad = clampV(tr.crown_whip_rad + tr.crown_whip_vel * dt, -0.95, 1.15);

        // Evaluate Bending Stress vs Dynamic Impact Green-Wood MOR (+50% FPL strain-rate factor!) & Root-Plate Anchor!
        const double m_base_knm = std::abs(m_restore + m_wind_nm * 0.22) * 0.001;
        const double m_mor_knm = analyticalTimberMorMomentKnm(tr.trunk_diam_m, sp.mor_mpa) * 1.55;
        const double m_root_knm = m_mor_knm * (0.48 + 0.95 * cfg_.soil_firmness);
        const double sig_ratio = m_base_knm / std::max(1.0, m_mor_knm);
        const double rt_ratio = m_base_knm / std::max(1.0, m_root_knm);
        tr.stress_ratio = std::max(tr.stress_ratio, sig_ratio);
        tr.root_ratio = std::max(tr.root_ratio, rt_ratio);

        // Plastic wood fiber compression lean above 50% of MOR!
        if (sig_ratio > 0.50 && tr.species != TreeSpeciesKind::Shrub) {
          const double target_lean = clampV(tr.bend_rad * 0.34, -0.35, 0.42);
          tr.plastic_lean_rad += (target_lean - tr.plastic_lean_rad) * clampV(dt * 3.5, 0.0, 1.0);
          tr.failure = TreeFailureState::WhippedPlasticLean;
        }

        // Real Structural Tree Fracture (Mid-Trunk Fibrous Snap vs Root-Plate Uprooting)!
        if (tr.species != TreeSpeciesKind::Shrub && (sig_ratio >= 1.0 || rt_ratio >= 1.0)) {
          if (rt_ratio > sig_ratio * 1.04) {
            // Soil root-plate fails first -> whole tree pivots out of the ground exposing root ball!
            tr.failure = TreeFailureState::UprootedRootPlate;
            tr.uproot_rad = std::max(0.08, std::abs(tr.bend_rad) * 0.65);
            tr.uproot_vel = std::max(1.6, std::abs(tr.bend_vel) + u_abs * 0.018);
            spawnDustSmokeBurst(tr.x, 0.4, tr.z, tr.blast_dir_x * 4.5, 3.2, tr.blast_dir_z * 4.5, 1.8, 3.0, 2, 10);
          } else {
            // Fibrous Mid-Trunk Bending Snap -> stump stays anchored, upper trunk+crown tumbles 6-DOF into clearing!
            tr.failure = TreeFailureState::SnappedMidTrunk;
            const double snap_y = tr.height_m * tr.snap_height_norm;
            tr.upper_x = tr.x;
            tr.upper_y = 0.0;
            tr.upper_z = tr.z;
            const double launch_v = clampV(4.2 + u_abs * 0.045, 4.0, 14.5);
            tr.upper_vx = tr.blast_dir_x * launch_v;
            tr.upper_vy = 1.8 + 0.018 * u_abs;
            tr.upper_vz = tr.blast_dir_z * launch_v;
            tr.upper_rx = tr.bend_rad * tr.blast_dir_z;
            tr.upper_ry = 0.0;
            tr.upper_rz = -tr.bend_rad * tr.blast_dir_x;
            const double spin = clampV(1.4 + u_abs * 0.010, 1.1, 3.2);
            tr.upper_wx = spin * tr.blast_dir_z;
            tr.upper_wy = 0.5 * hashDet(tr.id * 59 + 11);
            tr.upper_wz = -spin * tr.blast_dir_x;
            tr.bend_rad *= 0.35;  // Stump recoils upright after upper crown detaches!
            tr.bend_vel = -tr.bend_vel * 0.55;
            spawnSplinterBurst(tr, snap_y, wind_ms, 22);
            spawnBarkBurst(tr, snap_y, wind_ms, 14);
            spawnTornBranch(tr, wind_ms, 3);
            spawnLeafBurst(tr, wind_ms, 28);
          }
        }
      } else if (tr.failure == TreeFailureState::SnappedMidTrunk) {
        // Remaining lower stump vibrates back to rest; detached upper trunk+crown flies 6-DOF in blast wind!
        const double alpha_stump = -(k_rot * 3.8 * tr.bend_rad + c_rot * 2.2 * tr.bend_vel) / j_rot;
        tr.bend_vel += alpha_stump * dt;
        tr.bend_rad = clampV(tr.bend_rad + tr.bend_vel * dt, -0.45, 0.45);

        if (!tr.upper_grounded) {
          // Moderate aerodynamic carry so broken DriveSim crowns crash & tumble right inside the forest!
          const double drag_acc = clampV((wind_ms * 0.18 - (tr.upper_vx * tr.blast_dir_x + tr.upper_vz * tr.blast_dir_z)) * 0.45,
                                         -12.0, 12.0);
          tr.upper_vx += tr.blast_dir_x * drag_acc * dt;
          tr.upper_vz += tr.blast_dir_z * drag_acc * dt;
          tr.upper_vy -= kGravity * dt;
          tr.upper_x += tr.upper_vx * dt;
          tr.upper_y += tr.upper_vy * dt;
          tr.upper_z += tr.upper_vz * dt;
          tr.upper_rx += tr.upper_wx * dt;
          tr.upper_ry += tr.upper_wy * dt;
          tr.upper_rz += tr.upper_wz * dt;

          // Ground impact check for the snapped crown center
          const double crown_cy = tr.upper_y + tr.height_m * (tr.snap_height_norm + 0.25) *
                                  std::max(0.12, std::cos(std::hypot(tr.upper_rx, tr.upper_rz)));
          if (crown_cy <= 1.25 && tr.upper_vy < 0.0) {
            tr.upper_vy *= -0.18;
            tr.upper_vx *= 0.48;
            tr.upper_vz *= 0.48;
            tr.upper_wx *= 0.42;
            tr.upper_wy *= 0.42;
            tr.upper_wz *= 0.42;
            if (std::abs(tr.upper_vy) < 0.65 && std::hypot(tr.upper_vx, tr.upper_vz) < 1.2) {
              tr.upper_grounded = true;
            }
            if (sub == 0) {
              spawnDustSmokeBurst(tr.upper_x, 0.6, tr.upper_z, tr.upper_vx * 0.4, 2.8, tr.upper_vz * 0.4, 1.6, 2.4, 2, 6);
            }
          }
        }
      } else if (tr.failure == TreeFailureState::UprootedRootPlate) {
        // Whole tree pivots out of the soil around root hinge until slamming onto the ground (~83 deg)!
        const double max_fall = 1.44;
        if (tr.uproot_rad < max_fall) {
          const double grav_acc = (kGravity * 1.45 / std::max(3.0, tr.height_m)) * std::sin(std::max(0.12, tr.uproot_rad));
          const double wind_acc = (m_wind_nm * 0.45) / j_rot;
          tr.uproot_vel += (grav_acc + wind_acc - 0.55 * tr.uproot_vel) * dt;
          tr.uproot_rad += tr.uproot_vel * dt;
          if (tr.uproot_rad >= max_fall) {
            tr.uproot_rad = max_fall;
            tr.uproot_vel *= -0.16;
            if (sub == 0) {
              const double impact_x = tr.x + tr.blast_dir_x * tr.height_m * 0.65;
              const double impact_z = tr.z + tr.blast_dir_z * tr.height_m * 0.65;
              spawnDustSmokeBurst(impact_x, 0.7, impact_z, tr.blast_dir_x * 3.5, 3.5, tr.blast_dir_z * 3.5, 2.0, 2.8, 2, 10);
              spawnTornBranch(tr, 24.0, 2);
              spawnLeafBurst(tr, 24.0, 18);
            }
          }
        }
        tr.bend_rad *= std::exp(-3.5 * dt);
        tr.crown_whip_rad *= std::exp(-3.5 * dt);
      }
    }
  }

  // 2. Step 6-DOF Sheared Forked Branch Limbs (flying, tumbling, stripping leaves & littering terrain/road!)
  for (auto& br : branches_) {
    const double dx = br.x - cfg_.blast_x;
    const double dz = br.z - cfg_.blast_z;
    const double r = std::max(2.0, std::hypot(dx, dz));
    double pp = 0.0, qp = 0.0, uw = 0.0, ta = 0.0, tp = 0.3;
    if (detonated_) sampleBlastFieldAt(r, blast_age_s_, pp, qp, uw, ta, tp);

    if (!br.grounded) {
      const double target_vx = (dx / r) * (uw * 0.22);
      const double target_vz = (dz / r) * (uw * 0.22);
      br.vx += (target_vx - br.vx) * clampV(dt_frame * 1.15, 0.0, 1.0);
      br.vz += (target_vz - br.vz) * clampV(dt_frame * 1.15, 0.0, 1.0);
      br.vy -= kGravity * dt_frame;  // Strict 1.0 * 9.81 m/s^2 gravity on severed limbs!
      br.x += br.vx * dt_frame;
      br.y += br.vy * dt_frame;
      br.z += br.vz * dt_frame;
      br.rx += br.wx * dt_frame;
      br.ry += br.wy * dt_frame;
      br.rz += br.wz * dt_frame;
      // Attached leaves continue stripping off flying branch in supersonic wind!
      if (std::abs(uw) > 45.0 && br.leaf_frac > 0.12) {
        br.leaf_frac = std::max(0.12, br.leaf_frac - 0.65 * dt_frame);
      }
      if (br.y <= 0.28) {
        br.y = 0.28;
        br.vy *= -0.22;
        br.vx *= 0.52;
        br.vz *= 0.52;
        br.wx *= 0.45;
        br.wy *= 0.45;
        br.wz *= 0.45;
        if (std::abs(br.vy) < 0.45 && std::hypot(br.vx, br.vz) < 0.9) {
          br.grounded = true;
          br.vy = 0.0;
        }
      }
    } else if (std::abs(uw) > 30.0) {
      // Strong wind or negative suction slides grounded branches slightly across the ground/asphalt!
      br.x += (dx / r) * clampV(uw * 0.04, -4.5, 4.5) * dt_frame;
      br.z += (dz / r) * clampV(uw * 0.04, -4.5, 4.5) * dt_frame;
      br.ry += 0.6 * dt_frame;
    }
  }

  // 3. Step all 3D blast particles (torn fluttering leaves carried outward -> sucked backward in negative phase!)
  for (std::size_t i = 0; i < particles_.size();) {
    auto& p = particles_[i];
    p.age_s += dt_frame;
    if (p.age_s >= p.max_age_s) {
      particles_.erase(particles_.begin() + static_cast<std::ptrdiff_t>(i));
      continue;
    }
    const double dx = p.x - cfg_.blast_x;
    const double dz = p.z - cfg_.blast_z;
    const double r = std::max(2.0, std::hypot(dx, dz));
    double pp = 0.0, qp = 0.0, uw = 0.0, ta = 0.0, tp = 0.3;
    if (detonated_) sampleBlastFieldAt(r, blast_age_s_, pp, qp, uw, ta, tp);

    if (p.kind == 0) {
      // Torn foliage leaf card: light aerodynamic flutter, sweeps outward in +phase & sucks BACKWARD in -phase!
      const double target_vx = (dx / r) * (uw * 0.42);
      const double target_vz = (dz / r) * (uw * 0.42);
      p.vx += (target_vx - p.vx) * clampV(dt_frame * 2.8, 0.0, 1.0);
      p.vz += (target_vz - p.vz) * clampV(dt_frame * 2.8, 0.0, 1.0);
      p.vy += (-2.2 + 1.8 * std::sin(sim_time_s_ * 7.5 + p.rx)) * dt_frame;
      p.x += p.vx * dt_frame;
      p.y += p.vy * dt_frame;
      p.z += p.vz * dt_frame;
      p.rx += p.wx * dt_frame;
      p.ry += p.wy * dt_frame;
      p.rz += p.wz * dt_frame;
      if (p.y < 0.08) { p.y = 0.08; p.vx *= 0.65; p.vz *= 0.65; p.vy = 0.0; }
    } else if (p.kind == 1 || p.kind == 4) {
      // Heavy wood splinter (kind 1) or flat curved outer bark slab (kind 4 — higher wind drag!)
      const double drag_k = (p.kind == 4) ? 1.55 : 0.72;
      const double target_vx = (dx / r) * (uw * (p.kind == 4 ? 0.30 : 0.20));
      const double target_vz = (dz / r) * (uw * (p.kind == 4 ? 0.30 : 0.20));
      p.vx += (target_vx - p.vx) * clampV(dt_frame * drag_k, 0.0, 1.0);
      p.vz += (target_vz - p.vz) * clampV(dt_frame * drag_k, 0.0, 1.0);
      p.vy -= kGravity * dt_frame;
      p.x += p.vx * dt_frame;
      p.y += p.vy * dt_frame;
      p.z += p.vz * dt_frame;
      p.rx += p.wx * dt_frame;
      p.ry += p.wy * dt_frame;
      p.rz += p.wz * dt_frame;
      if (p.y < 0.10) {
        p.y = 0.10;
        p.vy *= -0.16;
        p.vx *= 0.42;
        p.vz *= 0.42;
        p.wx *= 0.40;
        p.wy *= 0.40;
        p.wz *= 0.40;
      }
    } else {
      // Blast dust skirt / thermal pyrolysis smoke / fireball embers (buoyant rise + expansion!)
      p.vx *= std::exp(-0.85 * dt_frame);
      p.vz *= std::exp(-0.85 * dt_frame);
      p.vy += (p.kind == 3 ? 5.2 : 1.65) * dt_frame;
      p.x += p.vx * dt_frame;
      p.y += p.vy * dt_frame;
      p.z += p.vz * dt_frame;
      p.scale += (p.kind == 3 ? 2.2 : 1.35) * dt_frame;
    }
    ++i;
  }

  // 4. Populate live engineering telemetry summary!
  int n_intact = 0, n_whip = 0, n_snap = 0, n_uproot = 0;
  double leaf_sum = 0.0, branch_sum = 0.0, max_bend_rad = 0.0;
  bool any_positive = false, any_negative = false;
  for (const auto& tr : trees_) {
    leaf_sum += tr.leaf_keep;
    branch_sum += tr.branch_keep;
    max_bend_rad = std::max(max_bend_rad, std::max(std::abs(tr.bend_rad), tr.uproot_rad));
    if (tr.cur_wind_ms > 8.0) any_positive = true;
    if (tr.cur_wind_ms < -5.0) any_negative = true;
    switch (tr.failure) {
      case TreeFailureState::Intact: ++n_intact; break;
      case TreeFailureState::WhippedPlasticLean: ++n_whip; break;
      case TreeFailureState::SnappedMidTrunk: ++n_snap; break;
      case TreeFailureState::UprootedRootPlate: ++n_uproot; break;
    }
  }
  int air_leaves = 0, bark_n = 0, spl_n = 0;
  for (const auto& p : particles_) {
    if (p.kind == 0) ++air_leaves;
    else if (p.kind == 1) ++spl_n;
    else if (p.kind == 4) ++bark_n;
  }

  summary_.sim_time_s = sim_time_s_;
  summary_.blast_age_s = blast_age_s_;
  summary_.shock_radius_m = shock_radius_m_;
  summary_.shock_mach = shock_speed_ms_ / kSoundSpeed0;
  // Expanding boiling cauliflower fireball core rising via thermal buoyancy
  const double fb_scale = clampV(1.8 + 0.42 * std::cbrt(cfg_.tnt_yield_kg), 2.6, 11.5);
  summary_.fireball_radius_m = detonated_ ? fb_scale * (1.0 - std::exp(-blast_age_s_ * 4.5)) * (1.0 + 0.25 * std::min(3.5, blast_age_s_)) : 0.0;
  summary_.fireball_y_m = std::max(2.2, cfg_.height_of_burst_m * 0.48) + blast_age_s_ * 3.8;
  summary_.fireball_intensity = detonated_ ? std::exp(-blast_age_s_ * 0.62) : 0.0;
  summary_.thermal_flash_intensity = (detonated_ && has_thermal_flash) ? std::exp(-blast_age_s_ * 5.2) : 0.0;
  summary_.peak_overpressure_kpa = peak_p_seen_;
  summary_.peak_wind_ms = peak_wind_seen_;
  summary_.min_suction_wind_ms = min_suction_seen_;
  summary_.avg_leaf_retention_pct = trees_.empty() ? 100.0 : (leaf_sum / static_cast<double>(trees_.size())) * 100.0;
  summary_.avg_branch_retention_pct = trees_.empty() ? 100.0 : (branch_sum / static_cast<double>(trees_.size())) * 100.0;
  summary_.max_bend_deg = max_bend_rad * (180.0 / kPi);
  summary_.total_trees = static_cast<int>(trees_.size());
  summary_.intact_trees = n_intact;
  summary_.whipped_trees = n_whip;
  summary_.snapped_trees = n_snap;
  summary_.uprooted_trees = n_uproot;
  summary_.torn_branches = static_cast<int>(branches_.size());
  summary_.airborne_leaves = air_leaves;
  summary_.total_leaves_torn = total_leaves_torn_;
  summary_.bark_shards = bark_n;
  summary_.wood_splinters = spl_n;
  summary_.active_particles = static_cast<int>(particles_.size());

  if (!detonated_) {
    summary_.blast_phase = 0;
    summary_.status_label = "FOREST STAND ARMED";
  } else if (blast_age_s_ < 0.10 && has_thermal_flash) {
    summary_.blast_phase = 1;
    summary_.status_label = "THERMAL RADIATION FLASH — CANOPY PYROLYSIS";
  } else if (any_positive) {
    summary_.blast_phase = 2;
    summary_.status_label = "SUPERSONIC POSITIVE BLAST WAVE SWEEP";
  } else if (any_negative) {
    summary_.blast_phase = 3;
    summary_.status_label = "NEGATIVE SUCTION PHASE — REVERSE REBOUND";
  } else {
    summary_.blast_phase = 4;
    summary_.status_label = (n_snap + n_uproot > 0) ? "POST-BLAST FOREST BLOWDOWN & DEFOLIATION" : "ELASTIC CANOPY RECOVERY";
  }
  return summary_;
}

std::string TreeBlastWave3DSolver::statusJson() const {
  char buf[760];
  std::snprintf(
      buf, sizeof(buf),
      "{\"preset\":\"%s\",\"layout\":\"%s\",\"t\":%.3f,\"rs\":%.1f,\"mach\":%.2f,"
      "\"p_kpa\":%.1f,\"u_pos\":%.1f,\"u_neg\":%.1f,\"leaf\":%.1f,\"brk_pct\":%.1f,\"bend\":%.1f,"
      "\"tot\":%d,\"int\":%d,\"whip\":%d,\"snap\":%d,\"upr\":%d,\"brn\":%d,\"lvs\":%d,\"bark\":%d,\"spl\":%d,\"pts\":%d,\"ph\":%d,\"st\":\"%s\"}",
      treeBlastPresetLabel(cfg_.preset), treeBlastStandLayoutLabel(cfg_.layout),
      summary_.blast_age_s, summary_.shock_radius_m, summary_.shock_mach,
      summary_.peak_overpressure_kpa, summary_.peak_wind_ms, summary_.min_suction_wind_ms,
      summary_.avg_leaf_retention_pct, summary_.avg_branch_retention_pct, summary_.max_bend_deg,
      summary_.total_trees, summary_.intact_trees, summary_.whipped_trees,
      summary_.snapped_trees, summary_.uprooted_trees, summary_.torn_branches,
      summary_.airborne_leaves, summary_.bark_shards, summary_.wood_splinters, summary_.active_particles,
      summary_.blast_phase, summary_.status_label.c_str());
  return buf;
}

}  // namespace ms

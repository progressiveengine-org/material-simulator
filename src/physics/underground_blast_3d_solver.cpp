// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/underground_blast_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kRhoAir0 = 1.225;

double clampV(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

double hashDet(int s) noexcept {
  unsigned int x = static_cast<unsigned int>(s * 747796405u + 2891336453u);
  x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
  x = (x >> 22u) ^ x;
  return static_cast<double>(x & 0xFFFFu) / 32768.0 - 1.0;
}

/// Unconditionally stable analytical semi-implicit Newtonian 6-DOF rigid-body substep:
///   strict 1.0 * 9.81 m/s^2 gravity + exact quadratic air drag + inelastic bounce + Coulomb dry friction!
void stepUndergroundBallisticBody(double& x, double& y, double& z,
                                  double& vx, double& vy, double& vz,
                                  double& rx, double& ry, double& rz,
                                  double& wx, double& wy, double& wz,
                                  double mass_kg, double area_m2, double cd,
                                  double wind_x, double wind_z,
                                  double floor_y, double restitution, double mu_coulomb,
                                  double dt, bool& grounded, bool& newly_grounded) noexcept {
  newly_grounded = false;
  if (grounded) return;

  const double m = std::max(0.01, mass_kg);
  const double vx_star = vx;
  const double vy_star = vy - kGravity * dt;
  const double vz_star = vz;

  const double vrx = wind_x - vx_star;
  const double vry = -vy_star;
  const double vrz = wind_z - vz_star;
  const double vrel = std::sqrt(vrx * vrx + vry * vry + vrz * vrz);
  const double drag_c = (0.5 * kRhoAir0 * cd * area_m2) / m;
  const double inv_damp = 1.0 / (1.0 + drag_c * vrel * dt);

  vx = wind_x - vrx * inv_damp;
  vy = -vry * inv_damp;
  vz = wind_z - vrz * inv_damp;

  x += vx * dt;
  y += vy * dt;
  z += vz * dt;

  const double rot_damp = std::exp(-clampV(0.35 * kRhoAir0 * (area_m2 / m), 0.03, 5.0) * dt);
  wx *= rot_damp;
  wy *= rot_damp;
  wz *= rot_damp;
  rx += wx * dt;
  ry += wy * dt;
  rz += wz * dt;

  if (y <= floor_y) {
    y = floor_y;
    if (vy < 0.0) {
      const double j_n = -(1.0 + restitution) * vy;
      vy = -vy * restitution;
      const double vh = std::hypot(vx, vz);
      if (vh > 1.0e-4) {
        const double dv_fric = std::min(vh, mu_coulomb * j_n + mu_coulomb * kGravity * dt);
        const double sc = (vh - dv_fric) / vh;
        vx *= sc;
        vz *= sc;
      }
      wx *= 0.38;
      wy *= 0.38;
      wz *= 0.38;
    } else {
      const double vh = std::hypot(vx, vz);
      if (vh > 1.0e-4) {
        const double dv_fric = std::min(vh, mu_coulomb * kGravity * dt);
        const double sc = (vh - dv_fric) / vh;
        vx *= sc;
        vz *= sc;
      }
    }
    if (std::abs(vy) < 0.35 && std::hypot(vx, vz) < 0.45) {
      vx = 0.0;
      vy = 0.0;
      vz = 0.0;
      wx = 0.0;
      wy = 0.0;
      wz = 0.0;
      grounded = true;
      newly_grounded = true;
    }
  }
}

}  // namespace

UndergroundBlastPreset parseUndergroundBlastPreset(const std::string& s) noexcept {
  if (s == "granite_spall_2kt" || s == "granite") return UndergroundBlastPreset::GraniteSpall2Kt;
  if (s == "deep_subsidence_400t" || s == "subsidence" || s == "camouflet") {
    return UndergroundBlastPreset::DeepSubsidence400t;
  }
  if (s == "shallow_venting_150t" || s == "shallow") return UndergroundBlastPreset::ShallowVenting150t;
  return UndergroundBlastPreset::OptimumCrater1Kt;
}

const char* undergroundBlastPresetLabel(UndergroundBlastPreset p) noexcept {
  switch (p) {
    case UndergroundBlastPreset::OptimumCrater1Kt: return "optimum_crater_1kt";
    case UndergroundBlastPreset::GraniteSpall2Kt: return "granite_spall_2kt";
    case UndergroundBlastPreset::DeepSubsidence400t: return "deep_subsidence_400t";
    case UndergroundBlastPreset::ShallowVenting150t: return "shallow_venting_150t";
  }
  return "optimum_crater_1kt";
}

UndergroundRockType parseUndergroundRockType(const std::string& s) noexcept {
  if (s == "hard_granite" || s == "granite") return UndergroundRockType::HardGranite;
  if (s == "layered_limestone" || s == "limestone") return UndergroundRockType::LayeredLimestone;
  if (s == "wet_clay" || s == "clay") return UndergroundRockType::WetClay;
  return UndergroundRockType::DesertAlluvium;
}

const char* undergroundRockTypeLabel(UndergroundRockType r) noexcept {
  switch (r) {
    case UndergroundRockType::DesertAlluvium: return "desert_alluvium";
    case UndergroundRockType::HardGranite: return "hard_granite";
    case UndergroundRockType::LayeredLimestone: return "layered_limestone";
    case UndergroundRockType::WetClay: return "wet_clay";
  }
  return "desert_alluvium";
}

UndergroundFacilityKind parseUndergroundFacilityKind(const std::string& s) noexcept {
  if (s == "factory_and_tunnel" || s == "tunnel") return UndergroundFacilityKind::FactoryAndSubTunnel;
  if (s == "drilling_derrick" || s == "derrick") return UndergroundFacilityKind::DrillingDerrick;
  return UndergroundFacilityKind::FactoryWorkshop;
}

const char* undergroundFacilityKindLabel(UndergroundFacilityKind f) noexcept {
  switch (f) {
    case UndergroundFacilityKind::FactoryWorkshop: return "factory_workshop";
    case UndergroundFacilityKind::FactoryAndSubTunnel: return "factory_and_tunnel";
    case UndergroundFacilityKind::DrillingDerrick: return "drilling_derrick";
  }
  return "factory_workshop";
}

double UndergroundBlast3DSolver::rockDensityKgM3() const noexcept {
  switch (cfg_.rock) {
    case UndergroundRockType::DesertAlluvium: return 1950.0;
    case UndergroundRockType::HardGranite: return 2700.0;
    case UndergroundRockType::LayeredLimestone: return 2350.0;
    case UndergroundRockType::WetClay: return 2050.0;
  }
  return 1950.0;
}

double UndergroundBlast3DSolver::rockPWaveSpeedMs() const noexcept {
  switch (cfg_.rock) {
    case UndergroundRockType::DesertAlluvium: return 2400.0;
    case UndergroundRockType::HardGranite: return 5400.0;
    case UndergroundRockType::LayeredLimestone: return 3900.0;
    case UndergroundRockType::WetClay: return 1950.0;
  }
  return 2400.0;
}

void UndergroundBlast3DSolver::analyticalCraterDimensions(double yield_tons, double dob_m,
                                                          UndergroundRockType rock,
                                                          double& out_ra_m, double& out_da_m,
                                                          double& out_rc_m, double& out_lip_m,
                                                          bool& out_contained) noexcept {
  const double w_kt = std::max(0.01, yield_tons / 1000.0);
  const double w13 = std::cbrt(w_kt);
  const double w34 = std::pow(w_kt, 1.0 / 3.4);  // Nordyke gravity-corrected 1/3.4 scaling exponent!
  const double sdob = dob_m / w13;

  // Rock medium multipliers (Nordyke 1962 / Terhune 1970: WetClay > Alluvium > Limestone > HardGranite)
  double k_r = 1.0, k_d = 1.0, k_c = 1.0, rho = 1950.0;
  switch (rock) {
    case UndergroundRockType::DesertAlluvium:
      k_r = 1.00; k_d = 1.00; k_c = 1.00; rho = 1950.0; break;
    case UndergroundRockType::HardGranite:
      k_r = 0.78; k_d = 0.76; k_c = 0.76; rho = 2700.0; break;
    case UndergroundRockType::LayeredLimestone:
      k_r = 0.88; k_d = 0.86; k_c = 0.86; rho = 2350.0; break;
    case UndergroundRockType::WetClay:
      k_r = 1.15; k_d = 1.08; k_c = 1.08; rho = 2050.0; break;
  }

  // Hydrostatic vaporized cavity radius R_c ~ C * W_kt^(1/3) / (rho * g * DOB)^(1/4)
  const double overb_mpa = std::max(0.18, (rho * kGravity * std::max(6.0, dob_m)) / 1.0e6);
  out_rc_m = clampV(14.8 * k_c * w13 / std::pow(overb_mpa, 0.25), 4.5, 28.0);

  // Scaled depth of burial containment threshold (~78 m / kt^(1/3))
  out_contained = (sdob >= 78.0);

  if (out_contained) {
    // Deep Contained Camouflet -> Chimney Collapse -> Surface Subsidence Sinkhole (no throwout lip!)
    out_ra_m = clampV(out_rc_m * 1.85, 14.0, 42.0);
    out_da_m = clampV(out_rc_m * 0.78, 6.0, 18.0);
    out_lip_m = 0.0;
  } else {
    // Classic Nordyke bell-shaped crater efficiency curve peaking near sDOB ~ 38-45 m / kt^(1/3)
    const double u = sdob / 42.0;
    const double eff_r = clampV(0.58 + 0.56 * u - 0.14 * u * u, 0.35, 1.08);
    const double eff_d = clampV(0.42 + 0.88 * u - 0.30 * u * u, 0.25, 1.05);
    out_ra_m = clampV(46.0 * k_r * w34 * eff_r, 12.0, 62.0);
    out_da_m = clampV(24.0 * k_d * w34 * eff_d, 6.5, 34.0);
    out_lip_m = clampV(out_da_m * 0.22 * clampV(1.25 - 0.35 * u, 0.55, 1.15), 1.6, 8.0);
  }
}

double UndergroundBlast3DSolver::analyticalSeismicMagnitudeMb(double yield_tons,
                                                            UndergroundRockType rock) noexcept {
  const double w_kt = std::max(0.005, yield_tons / 1000.0);
  // Murphy (1981) / Ringdal et al.: hard granite couples ~0.45 m_b units higher than dry desert alluvium!
  double c0 = 4.00;
  switch (rock) {
    case UndergroundRockType::DesertAlluvium: c0 = 3.95; break;
    case UndergroundRockType::HardGranite: c0 = 4.42; break;
    case UndergroundRockType::LayeredLimestone: c0 = 4.22; break;
    case UndergroundRockType::WetClay: c0 = 4.10; break;
  }
  return c0 + 0.75 * std::log10(w_kt);
}

UndergroundBlast3DSolver::UndergroundBlast3DSolver(const UndergroundBlastConfig& cfg) {
  configure(cfg);
}

void UndergroundBlast3DSolver::configure(const UndergroundBlastConfig& cfg) {
  cfg_ = cfg;
  if (cfg_.yield_tons_tnt <= 0.0 || cfg_.depth_of_burial_m <= 0.0) {
    switch (cfg_.preset) {
      case UndergroundBlastPreset::OptimumCrater1Kt:
        cfg_.yield_tons_tnt = 1000.0;
        cfg_.depth_of_burial_m = 34.0;
        cfg_.rock = UndergroundRockType::DesertAlluvium;
        break;
      case UndergroundBlastPreset::GraniteSpall2Kt:
        cfg_.yield_tons_tnt = 2000.0;
        cfg_.depth_of_burial_m = 44.0;
        cfg_.rock = UndergroundRockType::HardGranite;
        break;
      case UndergroundBlastPreset::DeepSubsidence400t:
        cfg_.yield_tons_tnt = 400.0;
        cfg_.depth_of_burial_m = 72.0;
        cfg_.rock = UndergroundRockType::LayeredLimestone;
        break;
      case UndergroundBlastPreset::ShallowVenting150t:
        cfg_.yield_tons_tnt = 150.0;
        cfg_.depth_of_burial_m = 11.0;
        cfg_.rock = UndergroundRockType::WetClay;
        break;
    }
  }
  cfg_.yield_tons_tnt = clampV(cfg_.yield_tons_tnt, 25.0, 5000.0);
  cfg_.depth_of_burial_m = clampV(cfg_.depth_of_burial_m, 6.0, 78.0);
  buildSite();
  detonate();
}

void UndergroundBlast3DSolver::setLiveParams(double yield_tons_tnt, double depth_of_burial_m,
                                             UndergroundRockType rock, UndergroundFacilityKind facility) {
  cfg_.yield_tons_tnt = clampV(yield_tons_tnt, 25.0, 5000.0);
  cfg_.depth_of_burial_m = clampV(depth_of_burial_m, 6.0, 78.0);
  cfg_.rock = rock;
  cfg_.facility = facility;
  computeScaling();
}

void UndergroundBlast3DSolver::computeScaling() {
  const double w_kt = std::max(0.01, cfg_.yield_tons_tnt / 1000.0);
  scaled_dob_ = cfg_.depth_of_burial_m / std::cbrt(w_kt);
  analyticalCraterDimensions(cfg_.yield_tons_tnt, cfg_.depth_of_burial_m, cfg_.rock,
                             target_ra_m_, target_da_m_, target_rc_m_, target_lip_m_,
                             contained_camouflet_);
  const double cp = rockPWaveSpeedMs();
  // Real P-wave arrival time at ground zero surface + slight spall crack opening delay
  t_spall_s_ = std::max(0.012, cfg_.depth_of_burial_m / cp);
  if (contained_camouflet_) {
    dome_max_m_ = clampV(2.2 + 0.08 * target_rc_m_, 1.8, 4.4);
    t_vent_s_ = 0.85;  // Time of surface spall slap-down & start of deep chimney collapse!
  } else {
    dome_max_m_ = clampV(target_da_m_ * 0.72, 6.0, 21.0);
    t_vent_s_ = clampV(0.28 + 0.012 * cfg_.depth_of_burial_m, 0.32, 0.95);
  }
}

void UndergroundBlast3DSolver::buildSite() {
  computeScaling();
  terrain_y_.assign(static_cast<std::size_t>(kGridN * kGridN), 0.0);
  ejecta_dep_.assign(static_cast<std::size_t>(kGridN * kGridN), 0.0);
  blocks_.clear();
  factory_pieces_.clear();
  structs_.clear();
  trees_.clear();
  particles_.clear();

  sim_time_s_ = 0.0;
  blast_age_s_ = 0.0;
  vented_ = false;
  chimney_triggered_ = false;
  cur_dome_m_ = 0.0;
  cur_crater_frac_ = 0.0;
  cur_subsidence_frac_ = 0.0;
  cur_cavity_r_m_ = 0.0;
  cur_chimney_top_y_ = -cfg_.depth_of_burial_m + target_rc_m_;
  base_surge_r_m_ = 0.0;
  p_wave_r_m_ = 0.0;
  s_wave_r_m_ = 0.0;
  rayleigh_r_m_ = 0.0;
  dust_tick_ = 0;

  const double rho = rockDensityKgM3();
  int bid = 0;

  // 1. 140 Throwout Rock Boulders & Spall Bedrock Slabs (scheduled at dome breach for cratering shots,
  //    or small surface spall cobbles for contained shots!)
  const int n_boulders = 140;
  for (int i = 0; i < n_boulders; ++i) {
    UndergroundRockBlock3D b{};
    b.id = bid++;
    const bool is_slab = (i < 42);
    b.kind = is_slab ? 1 : 0;
    const double ang = (2.0 * kPi * (static_cast<double>(i) * 0.61803398875)) + 0.15 * hashDet(i * 19 + 3);
    const double r_frac = std::sqrt((static_cast<double>(i % 70) + 0.5) / 70.0);
    const double r0 = (contained_camouflet_ ? (target_ra_m_ * 0.85) : (target_ra_m_ * 0.72)) * r_frac;
    b.x = std::cos(ang) * r0;
    b.z = std::sin(ang) * r0;
    b.y = 0.4 + 0.6 * std::abs(hashDet(i * 23 + 5));

    // Authentic rock boulder / megablock size spectrum (bigger blocks in Hard Granite!)
    const double gran_boost = (cfg_.rock == UndergroundRockType::HardGranite) ? 1.38 : 1.0;
    const double sz = (is_slab ? (0.95 + 0.85 * std::abs(hashDet(i * 31 + 7)))
                               : (0.42 + 0.78 * std::abs(hashDet(i * 37 + 11)))) * gran_boost;
    b.hx = sz * (0.85 + 0.35 * std::abs(hashDet(i * 41 + 13)));
    b.hy = is_slab ? (sz * 0.38) : (sz * (0.72 + 0.30 * std::abs(hashDet(i * 43 + 17))));
    b.hz = sz * (0.80 + 0.35 * std::abs(hashDet(i * 47 + 19)));
    // Genuine volumetric mass m = rho * V * 0.68 (irregular polyhedron packing factor -> 120 kg .. 18,000 kg!)
    const double vol_m3 = 8.0 * b.hx * b.hy * b.hz * 0.68;
    b.mass_kg = std::max(85.0, vol_m3 * rho);
    b.area_m2 = std::max(0.25, 3.2 * std::pow(vol_m3, 2.0 / 3.0));
    b.stratum = (r_frac < 0.35) ? 3 : ((r_frac < 0.65) ? 2 : ((r_frac < 0.85) ? 1 : 0));
    b.rx = hashDet(i * 53 + 1) * kPi;
    b.ry = hashDet(i * 59 + 3) * kPi;
    b.rz = hashDet(i * 61 + 5) * kPi;
    b.launch_t_s = t_vent_s_ + 0.04 + 0.38 * r_frac;
    b.active = false;
    blocks_.push_back(b);
  }

  // 2. 48 Underground Rubble-Chimney Collapse Blocks (visible right inside the z = 0 geological cutaway!)
  const double chim_h = std::max(14.0, cfg_.depth_of_burial_m - target_rc_m_ * 0.65);
  for (int ci = 0; ci < 48; ++ci) {
    UndergroundRockBlock3D b{};
    b.id = bid++;
    b.kind = 2;
    const int tier = ci / 4;      // 12 vertical tiers from cavity roof upward toward surface!
    const int slot = ci % 4;
    const double y_frac = (static_cast<double>(tier) + 0.5) / 12.0;
    const double r_ch = target_rc_m_ * (0.82 - 0.14 * y_frac);
    b.x = (-0.75 + 0.50 * static_cast<double>(slot)) * r_ch + 0.6 * hashDet(ci * 17 + 3);
    b.y = -cfg_.depth_of_burial_m + target_rc_m_ * 0.85 + y_frac * chim_h * 0.88;
    b.z = -1.2 - 3.6 * std::abs(hashDet(ci * 29 + 7));  // Just behind cutaway face z <= 0!
    b.hx = 1.15 + 0.55 * std::abs(hashDet(ci * 31 + 11));
    b.hy = 0.85 + 0.45 * std::abs(hashDet(ci * 37 + 13));
    b.hz = 1.05 + 0.50 * std::abs(hashDet(ci * 41 + 17));
    const double vol_m3 = 8.0 * b.hx * b.hy * b.hz * 0.72;
    b.mass_kg = std::max(1200.0, vol_m3 * rho);
    b.area_m2 = 3.2 * std::pow(vol_m3, 2.0 / 3.0);
    b.stratum = (b.y < -38.0) ? 3 : ((b.y < -20.0) ? 2 : ((b.y < -6.0) ? 1 : 0));
    b.heat = (tier < 3) ? (0.85 - 0.22 * tier) : 0.0;
    // Bottom arch blocks detach first, migrating upward as the chimney propagates!
    b.launch_t_s = t_vent_s_ + 0.18 + 0.14 * static_cast<double>(tier) + 0.05 * static_cast<double>(slot);
    b.active = contained_camouflet_;  // Always active in deep contained camouflet; cratering uses throwout!
    blocks_.push_back(b);
  }

  // 3. Surface Facility Directly Over Ground Zero:
  //    Default = Full 37 m x 17 m Brick-and-Steel Industrial Factory Workshop + 22 m Boiler Smokestack + Crane + Machines!
  if (cfg_.facility != UndergroundFacilityKind::DrillingDerrick) {
    int fid = 0;
    auto addFP = [&](int kind, int var, double x, double y, double z,
                     double hx, double hy, double hz, double rx, double ry, double rz,
                     double mass_kg, double area_m2, double cd, bool flat_sheet,
                     double fail_heave, double fail_slope) {
      UndergroundFactoryPiece3D p{};
      p.id = fid++;
      p.kind = kind;
      p.variant = var;
      p.hx = hx; p.hy = hy; p.hz = hz;
      p.mass_kg = mass_kg;
      p.area_m2 = area_m2;
      p.cd = cd;
      p.flat_sheet = flat_sheet;
      p.init_x = x; p.init_y = y; p.init_z = z;
      p.x = x; p.y = y; p.z = z;
      p.rx = rx; p.ry = ry; p.rz = rz;
      p.fail_heave_m = fail_heave;
      p.fail_slope = fail_slope;
      factory_pieces_.push_back(p);
    };

    // 3a. 12 Reinforced Concrete Foundation Slabs (6 x 2 grid over x in [-18.5, +18.5], z in [-18.5, -1.5], ~16.5 t each!)
    for (int ix = 0; ix < 6; ++ix) {
      const double cx = -15.4 + static_cast<double>(ix) * 6.16;
      for (int iz = 0; iz < 2; ++iz) {
        const double cz = -5.7 - static_cast<double>(iz) * 8.5;
        addFP(0, 0, cx, 0.32, cz, 3.02, 0.32, 4.18, 0.0, 0.0, 0.0,
              16500.0, 12.0, 1.05, false, 1.65, 0.14);
      }
    }

    // 3b. 44 Staggered Red-Brick Masonry Perimeter Wall Blocks (with bay window openings on South facade!)
    const double bh = 1.62;
    // South wall (z = -1.65, facing cutaway camera — 3 window openings in rows 1-2 so crane & machines show through!)
    for (int r = 0; r < 4; ++r) {
      const int cols = 8;
      const double bw = 36.8 / static_cast<double>(cols);
      for (int c = 0; c < cols; ++c) {
        if ((r == 1 || r == 2) && (c == 1 || c == 3 || c == 5 || c == 6)) continue;
        const double cx = -18.4 + (static_cast<double>(c) + 0.5) * bw;
        const double cy = 0.64 + (static_cast<double>(r) + 0.5) * bh;
        addFP(1, (r + c) % 3, cx, cy, -1.65, bw * 0.49, bh * 0.49, 0.24, 0.0, 0.0, 0.0,
              1900.0 * (8.0 * bw * 0.49 * bh * 0.49 * 0.24), 4.0 * bw * 0.49 * bh * 0.49, 1.08, false,
              0.95 + 0.20 * (3 - r), 0.08 + 0.02 * (3 - r));
      }
    }
    // North rear brick wall (z = -18.35, 3 rows x 4 wide bays = 12 blocks)
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        const double cx = -13.8 + static_cast<double>(c) * 9.2;
        const double cy = 0.64 + (static_cast<double>(r) + 0.5) * 2.15;
        addFP(1, (r + c) % 3, cx, cy, -18.35, 4.52, 1.06, 0.24, 0.0, 0.0, 0.0,
              1900.0 * 9.2 * 2.12 * 0.48, 19.0, 1.08, false, 1.15, 0.10);
      }
    }
    // West & East brick gable walls (x = -18.5 & +18.5, 4 blocks each = 8 blocks)
    for (int side = 0; side < 2; ++side) {
      const double gx = (side == 0) ? -18.5 : 18.5;
      for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 2; ++c) {
          const double cz = -5.8 - static_cast<double>(c) * 8.4;
          const double cy = 0.64 + (static_cast<double>(r) + 0.5) * 3.2;
          addFP(1, (r + side) % 3, gx, cy, cz, 0.24, 1.56, 4.10, 0.0, 0.0, 0.0,
                1900.0 * 0.48 * 3.12 * 8.2, 24.0, 1.08, false, 1.25, 0.11);
        }
      }
    }

    // 3c. 18 Heavy Steel Portal Frame Columns & Pitched Roof Trusses (6 structural bays along x = -17.5..+17.5!)
    for (int bay = 0; bay < 6; ++bay) {
      const double bx = -17.5 + static_cast<double>(bay) * 7.0;
      addFP(2, 0, bx, 4.35, -2.05, 0.22, 3.75, 0.22, 0.0, 0.0, 0.0, 1850.0, 3.2, 1.15, false, 1.45, 0.12);
      addFP(2, 0, bx, 4.35, -17.95, 0.22, 3.75, 0.22, 0.0, 0.0, 0.0, 1850.0, 3.2, 1.15, false, 1.45, 0.12);
      addFP(2, 1, bx, 8.65, -10.0, 0.20, 0.42, 8.45, 0.0, 0.0, 0.0, 2650.0, 14.0, 1.15, false, 1.35, 0.11);
    }

    // 3d. 24 Corrugated Galvanized Steel Roof & Clerestory Cladding Sheets (~125-185 kg -> fly far on venting!)
    for (int bay = 0; bay < 6; ++bay) {
      const double cx = -15.0 + static_cast<double>(bay) * 6.0;
      addFP(3, 0, cx, 9.65, -5.8, 2.95, 0.06, 4.45, -0.18, 0.0, 0.0, 175.0, 26.2, 1.24, true, 0.85, 0.07);
      addFP(3, 0, cx, 9.65, -14.2, 2.95, 0.06, 4.45, 0.18, 0.0, 0.0, 175.0, 26.2, 1.24, true, 0.85, 0.07);
      // Upper corrugated wall frieze panels above the brick walls
      addFP(3, 1, cx, 7.65, -1.62, 2.95, 0.88, 0.06, 0.0, 0.0, 0.0, 115.0, 10.4, 1.22, true, 0.80, 0.07);
      addFP(3, 1, cx, 7.65, -18.38, 2.95, 0.88, 0.06, 0.0, 0.0, 0.0, 115.0, 10.4, 1.22, true, 0.80, 0.07);
    }

    // 3e. Heavy Yellow Overhead Bridge Crane Girder (26 t!) + 4 Green Heavy CNC / Hydraulic Press Machines (8-12 t each!)
    addFP(4, 1, -2.0, 6.75, -10.0, 0.85, 0.62, 7.65, 0.0, 0.0, 0.0, 26000.0, 12.0, 1.12, false, 1.55, 0.13);
    const double mx[4] = {-11.5, -3.5, 4.5, 12.0};
    for (int mi = 0; mi < 4; ++mi) {
      addFP(4, 2, mx[mi], 2.05, -9.8 + (mi % 2 == 0 ? 1.8 : -1.8), 1.65, 1.40, 1.35, 0.0, 0.0, 0.0,
            9500.0 + 1200.0 * static_cast<double>(mi % 2), 9.0, 1.10, false, 1.50, 0.13);
    }

    // 3f. 22 m Red-and-White Brick Factory Boiler Smokestack right beside East gable (x = +23.2, z = -10.0, 6 tiers x 4 arcs = 24!)
    for (int ti = 0; ti < 6; ++ti) {
      const double r_mid = 1.45 - 0.08 * static_cast<double>(ti);
      const double th = 3.55;
      const double cy = (static_cast<double>(ti) + 0.5) * th;
      const int cvar = (ti >= 4) ? ((ti % 2 == 0) ? 1 : 2) : 0;
      for (int ai = 0; ai < 4; ++ai) {
        const double ang = (ti % 2 == 1 ? 0.25 * kPi : 0.0) + 0.5 * kPi * static_cast<double>(ai);
        const double ax = 23.2 + std::cos(ang) * r_mid;
        const double az = -10.0 + std::sin(ang) * r_mid;
        addFP(5, cvar, ax, cy, az, 0.30, th * 0.49, r_mid * 0.72, 0.0, -ang, 0.0,
              1450.0, 4.2, 1.08, false, (ti == 0 ? 3.5 : 0.85 + 0.12 * ti), (ti == 0 ? 0.28 : 0.06));
      }
    }

    // 3g. 8 Breakable Industrial Bay Window Panes on South facade (shatter immediately on P-wave shock!)
    const int win_cols[4] = {1, 3, 5, 6};
    const double bw_w = 36.8 / 8.0;
    for (int wi = 0; wi < 4; ++wi) {
      const double wx = -18.4 + (static_cast<double>(win_cols[wi]) + 0.5) * bw_w;
      addFP(6, 0, wx, 0.64 + 2.0 * bh, -1.62, bw_w * 0.46, bh * 0.96, 0.05, 0.0, 0.0, 0.0,
            65.0, 12.0, 1.25, true, 0.20, 0.02);
    }

    // 3h. Optional Subsurface Reinforced Concrete Utility Tunnel / Underground Shelter at y = -18 m right inside the cutaway!
    if (cfg_.facility == UndergroundFacilityKind::FactoryAndSubTunnel) {
      for (int si = 0; si < 8; ++si) {
        const double tx = 20.0 + static_cast<double>(si % 4) * 4.4;
        const double ty = (si < 4) ? -15.4 : -20.6;
        addFP(7, si < 4 ? 0 : 1, tx, ty, -1.4, 2.12, 0.55, 2.2, 0.0, 0.0, 0.0,
              11500.0, 9.5, 1.05, false, 0.5, 0.05);
      }
    }
  } else {
    // Classic Emplacement Drilling Derrick right over Ground Zero
    structs_.push_back({0, 0,  0.0, 0.0, -3.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, false});
  }

  // Always include the 2 perimeter Reinforced Concrete Instrumentation Bunkers & 4 Seismic Telemetry Masts!
  structs_.push_back({1, 1, -46.0, 0.0, -24.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, false});
  structs_.push_back({2, 1,  52.0, 0.0, -20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, false});
  const double mast_pos[4][2] = {{-32.0, -14.0}, {34.0, -12.0}, {-66.0, -38.0}, {68.0, -34.0}};
  for (int i = 0; i < 4; ++i) {
    structs_.push_back({3 + i, 2, mast_pos[i][0], 0.0, mast_pos[i][1],
                        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, false});
  }

  // 4. 14 Genuine DriveSim High+ CC0 GLB Trees on the surrounding steppe (z <= -6 m so cleanly visible in Cutaway!)
  struct TSpot { double x, z, h, d, cr; TreeSpeciesKind sp; };
  const TSpot tspots[14] = {
      {-56.0, -12.0, 10.6, 0.46, 3.2, TreeSpeciesKind::Broadleaf},
      {-68.0, -22.0, 12.8, 0.44, 2.9, TreeSpeciesKind::Conifer},
      {-42.0, -48.0, 10.4, 0.47, 3.3, TreeSpeciesKind::Broadleaf},
      {-24.0, -64.0, 13.0, 0.45, 2.9, TreeSpeciesKind::Conifer},
      {  0.0, -68.0, 10.8, 0.49, 3.4, TreeSpeciesKind::Broadleaf},
      { 26.0, -62.0, 12.6, 0.44, 2.9, TreeSpeciesKind::Conifer},
      { 46.0, -48.0, 10.5, 0.48, 3.2, TreeSpeciesKind::Broadleaf},
      { 60.0, -14.0, 12.4, 0.43, 2.8, TreeSpeciesKind::Conifer},
      { 72.0, -28.0, 10.8, 0.49, 3.3, TreeSpeciesKind::Broadleaf},
      {-76.0, -48.0, 11.4, 0.50, 3.4, TreeSpeciesKind::Broadleaf},
      { 76.0, -52.0, 13.2, 0.46, 3.0, TreeSpeciesKind::Conifer},
      {-54.0, -68.0, 11.2, 0.48, 3.2, TreeSpeciesKind::Broadleaf},
      {-36.0, -28.0,  2.6, 0.11, 1.5, TreeSpeciesKind::Shrub},
      { 40.0, -26.0,  2.5, 0.11, 1.5, TreeSpeciesKind::Shrub},
  };
  for (int i = 0; i < 14; ++i) {
    BlastTreeInstance3D tr{};
    tr.id = i;
    tr.species = tspots[i].sp;
    tr.x = tspots[i].x;
    tr.z = tspots[i].z;
    tr.height_m = tspots[i].h;
    tr.trunk_diam_m = tspots[i].d;
    tr.crown_radius_m = tspots[i].cr;
    tr.yaw_rad = static_cast<double>(i) * 1.618;
    const double r = std::max(1.0, std::hypot(tr.x, tr.z));
    tr.blast_dir_x = tr.x / r;
    tr.blast_dir_z = tr.z / r;
    tr.snap_height_norm = 0.28 + 0.10 * std::abs(hashDet(i * 19 + 5));
    trees_.push_back(tr);
  }

  updateTerrainGrid();
}

void UndergroundBlast3DSolver::armIntactSite() {
  buildSite();
  detonated_ = false;
  summary_ = {};
  summary_.yield_tons_tnt = cfg_.yield_tons_tnt;
  summary_.depth_of_burial_m = cfg_.depth_of_burial_m;
  summary_.scaled_dob_m_kt13 = scaled_dob_;
  summary_.is_contained_camouflet = contained_camouflet_;
  summary_.cavity_max_radius_m = target_rc_m_;
  summary_.seismic_mb = analyticalSeismicMagnitudeMb(cfg_.yield_tons_tnt, cfg_.rock);
  summary_.boulders_total = 140;
  summary_.factory_total = static_cast<int>(factory_pieces_.size());
  summary_.regime_label = contained_camouflet_ ? "DEEP CONTAINED CAMOUFLET & SUBSIDENCE" : "OPTIMUM THROWOUT CRATERING";
  summary_.status_label = "SUBSURFACE CHARGE ARMED — DETONATE UNDERGROUND";
}

void UndergroundBlast3DSolver::detonate() {
  buildSite();
  detonated_ = true;
  blast_age_s_ = 0.0;
  summary_.blast_phase = 1;
  summary_.status_label = "SUBSURFACE DETONATION — CAVITY EXPANSION & SEISMIC P-WAVE";
}

double UndergroundBlast3DSolver::sampleEjectaDepositY(double x_m, double z_m) const noexcept {
  const double u = clampV((x_m + kHalfExtentM) / (2.0 * kHalfExtentM), 0.0, 0.9999) * static_cast<double>(kGridN - 1);
  const double v = clampV((z_m + kHalfExtentM) / (2.0 * kHalfExtentM), 0.0, 0.9999) * static_cast<double>(kGridN - 1);
  const int ix = std::min(kGridN - 2, static_cast<int>(u));
  const int iz = std::min(kGridN - 2, static_cast<int>(v));
  const double fx = u - ix, fz = v - iz;
  const double h00 = ejecta_dep_[static_cast<std::size_t>(iz * kGridN + ix)];
  const double h10 = ejecta_dep_[static_cast<std::size_t>(iz * kGridN + ix + 1)];
  const double h01 = ejecta_dep_[static_cast<std::size_t>((iz + 1) * kGridN + ix)];
  const double h11 = ejecta_dep_[static_cast<std::size_t>((iz + 1) * kGridN + ix + 1)];
  return (h00 * (1.0 - fx) + h10 * fx) * (1.0 - fz) + (h01 * (1.0 - fx) + h11 * fx) * fz;
}

void UndergroundBlast3DSolver::depositEjecta(double x_m, double z_m, double dh_m) noexcept {
  const int ix = std::clamp(static_cast<int>((x_m + kHalfExtentM) / (2.0 * kHalfExtentM) * (kGridN - 1)), 0, kGridN - 1);
  const int iz = std::clamp(static_cast<int>((z_m + kHalfExtentM) / (2.0 * kHalfExtentM) * (kGridN - 1)), 0, kGridN - 1);
  auto add = [&](int gx, int gz, double val) {
    if (gx < 0 || gx >= kGridN || gz < 0 || gz >= kGridN) return;
    double& h = ejecta_dep_[static_cast<std::size_t>(gz * kGridN + gx)];
    h = std::min(7.5, h + val);
  };
  add(ix, iz, dh_m);
  add(ix - 1, iz, dh_m * 0.42);
  add(ix + 1, iz, dh_m * 0.42);
  add(ix, iz - 1, dh_m * 0.42);
  add(ix, iz + 1, dh_m * 0.42);
}

double UndergroundBlast3DSolver::sampleTerrainY(double x_m, double z_m) const noexcept {
  const double r = std::hypot(x_m, z_m);
  // Subtle natural steppe rolling relief far from ground zero
  const double base_relief = 0.45 * std::sin(x_m * 0.045) * std::cos(z_m * 0.052) * clampV((r - 22.0) / 45.0, 0.0, 1.0);
  double h = base_relief;

  if (!detonated_) return h;

  const double ra = std::max(8.0, target_ra_m_);
  const double rn = r / ra;

  // 1. Expanding Dome Swell before venting / spall slap-down
  if (cur_dome_m_ > 0.01 && rn < 1.35) {
    const double dome_prof = std::pow(std::max(0.0, std::cos(0.5 * kPi * (rn / 1.35))), 1.7);
    h += cur_dome_m_ * dome_prof;
  }

  // 2. Dynamic Parabolic Crater Excavation Bowl + Overturned Structural Upheaval Lip (or Deep Subsidence Sinkhole!)
  if (contained_camouflet_) {
    if (cur_subsidence_frac_ > 0.001 && rn < 1.30) {
      // Smooth saucer-shaped Nevada Test Site subsidence sinkhole!
      const double s_prof = std::pow(std::max(0.0, 1.0 - (rn / 1.15) * (rn / 1.15)), 1.65);
      h -= target_da_m_ * cur_subsidence_frac_ * s_prof;
    }
  } else {
    if (cur_crater_frac_ > 0.001) {
      if (rn < 1.0) {
        // True parabolic crater bowl: z(r) = -D_a * (1 - (r/R_a)^2) with slight central fallback floor rounding
        const double bowl = (1.0 - rn * rn) * (0.94 + 0.06 * std::cos(rn * 3.0));
        h -= target_da_m_ * cur_crater_frac_ * bowl;
      }
      // Structural overturned strata rim peaking at r ~ 1.08 * R_a and decaying cleanly to r ~ 2.1 * R_a
      const double rim_u = (rn - 1.08) / 0.34;
      const double rim_upheaval = target_lip_m_ * 0.65 * cur_crater_frac_ * std::exp(-rim_u * rim_u);
      h += rim_upheaval;
    }
    // Add physically deposited landed-boulder ejecta rim blanket!
    h += sampleEjectaDepositY(x_m, z_m);
  }

  // 3. Propagating Surface Rayleigh Ground-Roll Seismic Wave (radial concentric ripple!)
  if (rayleigh_r_m_ > 4.0 && blast_age_s_ < 4.5) {
    const double dr = r - rayleigh_r_m_;
    const double env = std::exp(-(dr * dr) / 145.0) * std::exp(-blast_age_s_ * 0.72);
    const double amp = clampV(0.55 * std::cbrt(cfg_.yield_tons_tnt / 1000.0) * (34.0 / std::max(14.0, r)), 0.12, 1.65);
    h += amp * env * std::cos(dr * 0.45);
  }

  return h;
}

void UndergroundBlast3DSolver::updateTerrainGrid() {
  const double step_m = (2.0 * kHalfExtentM) / static_cast<double>(kGridN - 1);
  for (int iz = 0; iz < kGridN; ++iz) {
    const double z = -kHalfExtentM + static_cast<double>(iz) * step_m;
    for (int ix = 0; ix < kGridN; ++ix) {
      const double x = -kHalfExtentM + static_cast<double>(ix) * step_m;
      terrain_y_[static_cast<std::size_t>(iz * kGridN + ix)] = sampleTerrainY(x, z);
    }
  }
}

void UndergroundBlast3DSolver::spawnParticle(double x, double y, double z,
                                             double vx, double vy, double vz,
                                             double scale, double life_s, double heat,
                                             int kind, int count, int seed_base) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 1100) {
      auto it = std::find_if(particles_.begin(), particles_.end(),
                             [](const UndergroundParticle3D& q) { return q.kind == 0 || q.kind == 1; });
      if (it != particles_.end()) particles_.erase(it);
      else particles_.erase(particles_.begin());
    }
    const int sd = seed_base * 89 + k * 41 + static_cast<int>(sim_time_s_ * 120.0);
    UndergroundParticle3D p{};
    p.x = x + 1.2 * hashDet(sd + 1);
    p.y = y + 0.8 * hashDet(sd + 3);
    p.z = z + 1.2 * hashDet(sd + 5);
    p.vx = vx + (kind == 3 ? 3.5 : 4.5) * hashDet(sd + 7);
    p.vy = vy + (kind == 3 ? 2.5 : 3.0) * std::abs(hashDet(sd + 11));
    p.vz = vz + (kind == 3 ? 3.5 : 4.5) * hashDet(sd + 13);
    p.rx = hashDet(sd + 17) * kPi;
    p.ry = hashDet(sd + 19) * kPi;
    p.rz = hashDet(sd + 23) * kPi;
    p.wx = 6.5 * hashDet(sd + 29);
    p.wy = 7.2 * hashDet(sd + 31);
    p.wz = 6.0 * hashDet(sd + 37);
    p.scale = scale * (0.75 + 0.50 * std::abs(hashDet(sd + 41)));
    p.max_age_s = life_s * (0.82 + 0.36 * std::abs(hashDet(sd + 43)));
    p.heat = heat;
    p.kind = kind;
    if (kind == 3) {        // Small rock chip (~12 kg)
      p.mass_kg = 12.0 * p.scale; p.area_m2 = 0.06 * p.scale;
    } else if (kind == 4) { // Leaf sprig (0.015 kg)
      p.mass_kg = 0.015; p.area_m2 = 0.135;
    } else if (kind == 5) { // Wood splinter (1.5 kg)
      p.mass_kg = 1.5; p.area_m2 = 0.10;
    } else {
      p.mass_kg = 0.20; p.area_m2 = 0.45;
    }
    particles_.push_back(p);
  }
}

UndergroundBlastSummary UndergroundBlast3DSolver::step(double dt_s) {
  const double dt_frame = clampV(dt_s, 1.0e-4, 0.04);
  constexpr int kSub = 4;
  const double dt = dt_frame / static_cast<double>(kSub);

  const double cp = rockPWaveSpeedMs();
  const double cs = cp * 0.58;
  const double cr = cs * 0.92;  // Rayleigh surface wave speed!
  // Visual/seismic P-wave propagation speed scaled gently so users can watch the P/S rings sweep the 96 m cutaway
  // while keeping true physical wave speeds in seismic telemetry & spall arrival!
  const double cp_vis = clampV(cp * 0.032, 68.0, 165.0);
  const double cs_vis = cp_vis * 0.58;
  const double cr_vis = cs_vis * 0.92;

  for (int sub = 0; sub < kSub; ++sub) {
    sim_time_s_ += dt;
    if (detonated_) {
      blast_age_s_ += dt;

      // 1. Subsurface Vaporized Cavity Expansion (rapid initial expansion ~0.25 s to hydrostatic equilibrium R_c)
      const double cav_tau = 0.24;
      cur_cavity_r_m_ = target_rc_m_ * (1.0 - std::exp(-blast_age_s_ / cav_tau));

      // 2. Seismic P-wave, S-wave & Surface Rayleigh ground-roll wave radii
      p_wave_r_m_ = cp_vis * blast_age_s_;
      s_wave_r_m_ = cs_vis * blast_age_s_;
      rayleigh_r_m_ = std::max(0.0, cr_vis * (blast_age_s_ - t_spall_s_));

      // 3. Surface Dome Upheaval -> Venting & Crater Excavation (or Deep Spall Slap-Down -> Subsidence Sinkhole!)
      if (blast_age_s_ >= t_spall_s_) {
        const double t_after_spall = blast_age_s_ - t_spall_s_;
        if (contained_camouflet_) {
          // Contained Camouflet: brief ballistic spall slap-down dome (0..0.85 s), then chimney collapses & surface sinks!
          if (blast_age_s_ < t_vent_s_) {
            const double u = clampV(t_after_spall / std::max(0.15, t_vent_s_ - t_spall_s_), 0.0, 1.0);
            cur_dome_m_ = dome_max_m_ * std::sin(kPi * u);
          } else {
            cur_dome_m_ *= std::exp(-6.0 * dt);
            // Chimney roof migrates progressively upward over 2.6 s -> triggers circular subsidence sinkhole!
            const double t_ch = blast_age_s_ - t_vent_s_;
            const double ch_frac = clampV(t_ch / 2.2, 0.0, 1.0);
            cur_chimney_top_y_ = (-cfg_.depth_of_burial_m + target_rc_m_) * (1.0 - ch_frac);
            if (t_ch > 1.15) {
              const double sub_u = clampV((t_ch - 1.15) / 1.55, 0.0, 1.0);
              cur_subsidence_frac_ = sub_u * sub_u * (3.0 - 2.0 * sub_u);
            }
            if (!chimney_triggered_) {
              chimney_triggered_ = true;
              spawnParticle(0.0, 0.8, -2.0, 0.0, 2.5, 0.0, 4.2, 4.5, 0.0, 0, 18, 910);
            }
          }
        } else {
          // Optimum / Shallow Throwout Cratering: dramatic hemispherical earth dome -> rupture & venting -> crater excavation!
          if (blast_age_s_ < t_vent_s_) {
            const double u = clampV(t_after_spall / std::max(0.15, t_vent_s_ - t_spall_s_), 0.0, 1.0);
            cur_dome_m_ = dome_max_m_ * std::sin(0.5 * kPi * u);
          } else {
            const double t_v = blast_age_s_ - t_vent_s_;
            cur_dome_m_ = dome_max_m_ * std::exp(-t_v * 4.8);
            const double exc_u = clampV(t_v / 0.85, 0.0, 1.0);
            cur_crater_frac_ = exc_u * (2.0 - exc_u);
            // Radial base-surge dust ring rolls outward across the steppe around the crater!
            const double surge_v = clampV(24.0 * std::cbrt(cfg_.yield_tons_tnt / 1000.0) * std::exp(-t_v * 0.42), 2.5, 42.0);
            base_surge_r_m_ = std::min(92.0, base_surge_r_m_ + surge_v * dt);

            if (!vented_) {
              vented_ = true;
              // Initial violent incandescent cavity gas jet & dark soil/rock venting plume!
              const double jet_v = (cfg_.preset == UndergroundBlastPreset::ShallowVenting150t) ? 38.0 : 28.0;
              spawnParticle(0.0, cur_dome_m_ * 0.7, -2.5, 0.0, jet_v, 0.0, 4.8, 5.2, 0.95, 1, 24, 1200);
              spawnParticle(0.0, cur_dome_m_ * 0.5, -2.5, 0.0, jet_v * 0.85, 0.0, 1.4, 2.6, 1.0, 2, 32, 1300);
            }
            if (sub == 0 && t_v < 4.2) {
              ++dust_tick_;
              // Dense toroidal base-surge dust ring rolling outward along the ground around the crater rim!
              for (int sr = 0; sr < 3; ++sr) {
                const double ang_rear = -0.10 - (static_cast<double>(sr) * 0.31 + 0.30 * std::abs(hashDet(dust_tick_ * 43 + sr * 17))) * kPi;
                const double r_s = std::max(10.0, base_surge_r_m_ + 3.0 * hashDet(dust_tick_ * 19 + sr));
                const double bx = std::cos(ang_rear) * r_s;
                const double bz = std::sin(ang_rear) * r_s;
                const double by = sampleTerrainY(bx, bz) + 1.6;
                spawnParticle(bx, by, bz, std::cos(ang_rear) * surge_v * 0.68, 3.0,
                              std::sin(ang_rear) * surge_v * 0.68, 5.0, 4.4, 0.0, 0, 1, dust_tick_ + 2000 + sr * 31);
              }
              if (t_v < 1.8) {
                spawnParticle(0.0, 2.5, -2.5, 0.0, 18.0 * std::exp(-t_v * 0.7), 0.0, 5.6, 5.0,
                              std::max(0.0, 0.90 - t_v * 0.55), 1, 2, dust_tick_ + 2500);
              }
            }
          }
        }
      }

      // 4. Launch & Integrate ALL 188 6-DOF Rock Boulders, Spall Slabs & Chimney Collapse Blocks (TRUE NEWTONIAN F = m*a!)
      for (auto& blk : blocks_) {
        if (blk.kind == 2) {
          // Underground rubble-chimney collapse block (in deep contained camouflet!)
          if (!contained_camouflet_) {
            blk.active = false;
            continue;
          }
          blk.active = true;
          if (!blk.launched && blast_age_s_ >= blk.launch_t_s) {
            blk.launched = true;
            blk.vx = 1.4 * hashDet(blk.id * 17 + 1);
            blk.vy = -0.4;  // Detaches from fractured arch and falls strictly under -9.81 m/s^2!
            blk.vz = 0.8 * hashDet(blk.id * 23 + 3);
            blk.wx = 1.8 * hashDet(blk.id * 29 + 5);
            blk.wy = 1.6 * hashDet(blk.id * 31 + 7);
            blk.wz = 2.0 * hashDet(blk.id * 37 + 11);
          }
          if (blk.launched && !blk.grounded) {
            // Lands onto the lower molten cavity floor / stacking chimney rubble pile!
            const int tier = std::max(0, (blk.id - 140) / 4);
            const double cav_floor = -cfg_.depth_of_burial_m - target_rc_m_ * 0.65 + 1.65 * static_cast<double>(tier) + blk.hy;
            bool newly_g = false;
            stepUndergroundBallisticBody(blk.x, blk.y, blk.z, blk.vx, blk.vy, blk.vz,
                                         blk.rx, blk.ry, blk.rz, blk.wx, blk.wy, blk.wz,
                                         blk.mass_kg, blk.area_m2, 1.05, 0.0, 0.0,
                                         cav_floor, 0.14, 0.78, dt, blk.grounded, newly_g);
            if (newly_g && sub == 0) {
              spawnParticle(blk.x, cav_floor + 0.5, blk.z, 0.0, 2.2, 0.0, 2.6, 3.0, blk.heat, 0, 1, blk.id + 3100);
            }
          }
        } else {
          // Surface throwout boulder (kind 0) or spall bedrock slab (kind 1)
          if (!blk.launched && blast_age_s_ >= blk.launch_t_s) {
            if (contained_camouflet_ && blk.id >= 28) {
              // Contained camouflet has NO giant throwout curtain — only ~28 small spall slap-down rocks near surface!
              blk.active = false;
              continue;
            }
            blk.active = true;
            blk.launched = true;
            const double r0 = std::max(1.5, std::hypot(blk.x, blk.z));
            const double dir_x = blk.x / r0;
            const double dir_z = blk.z / r0;
            blk.y = sampleTerrainY(blk.x, blk.z) + blk.hy + 0.25;
            if (contained_camouflet_) {
              // Brief surface spall slap-down hop (~5-11 m/s upward, lands back in 1.2-2.2 s!)
              const double v_up = 5.5 + 5.5 * std::abs(hashDet(blk.id * 19 + 3));
              blk.vx = dir_x * (1.2 + 2.0 * std::abs(hashDet(blk.id * 23 + 5)));
              blk.vy = v_up;
              blk.vz = dir_z * (1.2 + 2.0 * std::abs(hashDet(blk.id * 23 + 5)));
            } else {
              // Classic Plowshare/Sedan conical throwout ejecta curtain:
              // Inner crater rocks launch steeper & faster (70-82 deg), outer rim slabs launch lower (46-64 deg)!
              const double r_norm = clampV(r0 / std::max(8.0, target_ra_m_), 0.08, 1.0);
              const double elev = clampV((1.38 - 0.56 * r_norm) + 0.08 * hashDet(blk.id * 17 + 1), 0.72, 1.44);
              const double mass_scale = clampV(std::pow(2200.0 / std::max(150.0, blk.mass_kg), 0.16), 0.62, 1.28);
              const double v_base = (16.5 + 13.5 * (1.0 - 0.55 * r_norm)) * std::cbrt(cfg_.yield_tons_tnt / 1000.0);
              const double v_mag = clampV(v_base * mass_scale * (0.86 + 0.28 * std::abs(hashDet(blk.id * 29 + 7))), 11.0, 32.0);
              blk.vx = dir_x * v_mag * std::cos(elev);
              blk.vy = v_mag * std::sin(elev);
              blk.vz = dir_z * v_mag * std::cos(elev);
            }
            const double spin = clampV(3.2 * std::pow(1500.0 / std::max(120.0, blk.mass_kg), 0.25), 0.8, 5.5);
            blk.wx = spin * hashDet(blk.id * 31 + 11);
            blk.wy = spin * hashDet(blk.id * 37 + 13);
            blk.wz = spin * hashDet(blk.id * 41 + 17);
            if (!contained_camouflet_ && blk.id % 3 == 0) {
              spawnParticle(blk.x, blk.y, blk.z, blk.vx * 0.85, blk.vy * 0.85, blk.vz * 0.85,
                            0.55, 7.5, 0.0, 3, 2, blk.id + 4000);
            }
          }
          if (blk.launched && !blk.grounded) {
            const double r_now = std::max(1.0, std::hypot(blk.x, blk.z));
            // Outward base-surge wind only near ground during active surge
            const double w_surge = (!contained_camouflet_ && blk.y < 14.0 && std::abs(r_now - base_surge_r_m_) < 16.0)
                                       ? clampV(22.0 * std::exp(-blast_age_s_ * 0.45), 0.0, 26.0)
                                       : 0.0;
            const double floor_y = sampleTerrainY(blk.x, blk.z) + blk.hy * 0.72;
            bool newly_g = false;
            stepUndergroundBallisticBody(blk.x, blk.y, blk.z, blk.vx, blk.vy, blk.vz,
                                         blk.rx, blk.ry, blk.rz, blk.wx, blk.wy, blk.wz,
                                         blk.mass_kg, blk.area_m2, 1.08,
                                         (blk.x / r_now) * w_surge, (blk.z / r_now) * w_surge,
                                         floor_y, 0.16, 0.78, dt, blk.grounded, newly_g);
            if (newly_g) {
              // Deposit landed boulder/ejecta mass onto the crater rim & surrounding terrain!
              if (!contained_camouflet_) {
                const double dh = clampV(std::cbrt(blk.mass_kg / 2400.0) * 0.18, 0.06, 0.42);
                depositEjecta(blk.x, blk.z, dh);
              }
              if (sub == 0) {
                spawnParticle(blk.x, floor_y + 0.3, blk.z, 0.0, 1.8, 0.0, 2.4, 3.0, 0.0, 0, 1, blk.id + 5000);
              }
            }
          } else if (blk.grounded) {
            // Keep landed rock resting tightly on the evolving terrain heightfield
            blk.y = sampleTerrainY(blk.x, blk.z) + blk.hy * 0.72;
          }
        }
      }

      // 4b. Step Industrial Factory Hall, Boiler Smokestack & Subsurface Tunnel Pieces (TRUE NEWTONIAN 6-DOF!)
      for (auto& fp : factory_pieces_) {
        if (fp.kind == 7) {
          // Subsurface RC Utility Tunnel / Shelter arch at y = -18 m: caves in when compressive P-wave hits!
          const double r_gz = std::hypot(fp.x, fp.y + cfg_.depth_of_burial_m);
          if (!fp.detached && p_wave_r_m_ >= r_gz && r_gz < target_rc_m_ * 3.8) {
            fp.detached = true;
            fp.damage = 1.0;
            fp.vx = (fp.x / std::max(1.0, r_gz)) * 2.2;
            fp.vy = (fp.variant == 0) ? -2.4 : 0.4;
            fp.wz = 1.4 * hashDet(fp.id * 29 + 3);
            if (sub == 0) spawnParticle(fp.x, fp.y, fp.z, 0.0, 1.0, 0.0, 2.5, 3.2, 0.0, 0, 2, fp.id + 7100);
          } else if (fp.detached && !fp.grounded) {
            const double tun_floor = -21.2 + fp.hy;
            bool newly_g = false;
            stepUndergroundBallisticBody(fp.x, fp.y, fp.z, fp.vx, fp.vy, fp.vz,
                                         fp.rx, fp.ry, fp.rz, fp.wx, fp.wy, fp.wz,
                                         fp.mass_kg, fp.area_m2, fp.cd, 0.0, 0.0,
                                         tun_floor, 0.12, 0.80, dt, fp.grounded, newly_g);
          }
          continue;
        }

        const double surf_y = sampleTerrainY(fp.x, fp.z);
        const double dh_dx = (sampleTerrainY(fp.x + 1.5, fp.z) - sampleTerrainY(fp.x - 1.5, fp.z)) / 3.0;
        const double dh_dz = (sampleTerrainY(fp.x, fp.z + 1.5) - sampleTerrainY(fp.x, fp.z - 1.5)) / 3.0;
        const double slope = std::hypot(dh_dx, dh_dz);
        const double r_xy = std::max(0.5, std::hypot(fp.x, fp.z));

        if (!fp.detached) {
          // Track elastic surface upheaval / subsidence tilt before anchor bolts & mortar snap!
          fp.y = fp.init_y + surf_y;
          fp.rz = clampV(dh_dx * 0.85, -0.45, 0.45);
          fp.rx = clampV(-dh_dz * 0.85, -0.45, 0.45);

          const bool wave_arrived = (blast_age_s_ >= t_spall_s_ + 0.02);
          const bool under_dome_or_sink = (std::abs(surf_y) >= fp.fail_heave_m || slope >= fp.fail_slope);
          const bool shock_break = (wave_arrived && fp.kind == 6);  // Windows shatter on initial P-wave spall!
          const bool vent_strip = (!contained_camouflet_ && vented_ && fp.kind == 3 && r_xy < target_ra_m_ * 1.15);
          const bool chimney_whip = (fp.kind == 5 && blast_age_s_ >= t_spall_s_ + 0.25 &&
                                     (slope > fp.fail_slope || rayleigh_r_m_ > r_xy * 0.85));

          if (under_dome_or_sink || shock_break || vent_strip || chimney_whip) {
            fp.detached = true;
            fp.damage = 1.0;
            const double dir_x = fp.x / r_xy;
            const double dir_z = fp.z / r_xy;
            if (contained_camouflet_) {
              // Deep Contained Camouflet: ZERO fake upward explosion! Foundation drops & tilts straight into sinkhole!
              const double pull_in = (r_xy < target_ra_m_ * 1.25) ? -1.4 : 0.3;
              fp.vx = dir_x * pull_in + 0.6 * hashDet(fp.id * 17 + 1);
              fp.vy = (fp.kind == 6) ? -0.5 : -0.35;
              fp.vz = dir_z * pull_in + 0.6 * hashDet(fp.id * 23 + 3);
              const double sp = clampV(1.6 * std::pow(2000.0 / std::max(100.0, fp.mass_kg), 0.22), 0.25, 3.2);
              fp.wx = sp * hashDet(fp.id * 29 + 5);
              fp.wy = sp * 0.5 * hashDet(fp.id * 31 + 7);
              fp.wz = sp * (-dir_x * 0.9 + 0.4 * hashDet(fp.id * 37 + 11));
            } else {
              // Throwout Cratering: rising +16 m earth dome imparts authentic mass-scaled upward & outward heave!
              const double r_n = clampV(r_xy / std::max(8.0, target_ra_m_), 0.05, 1.2);
              const double dome_v = clampV(dome_max_m_ * 1.25 * std::max(0.12, 1.0 - 0.65 * r_n), 2.5, 22.0);
              const double m_fac = clampV(std::pow(1800.0 / std::max(80.0, fp.mass_kg), 0.24), 0.42, 1.65);
              const double v_up = (fp.kind == 5) ? (1.2 * m_fac) : (dome_v * m_fac * (0.65 + 0.35 * std::abs(hashDet(fp.id * 19 + 3))));
              const double v_out = dome_v * m_fac * (0.35 + 0.55 * r_n);
              fp.vx = dir_x * v_out + 1.4 * hashDet(fp.id * 17 + 1);
              fp.vy = clampV(v_up, 0.5, 24.0);
              fp.vz = dir_z * v_out + 1.4 * hashDet(fp.id * 23 + 3);
              const double sp = clampV(2.6 * m_fac, 0.35, 5.2);
              fp.wx = sp * hashDet(fp.id * 29 + 5);
              fp.wy = sp * hashDet(fp.id * 31 + 7);
              fp.wz = sp * hashDet(fp.id * 37 + 11);
            }
            if (sub == 0 && (fp.kind == 1 || fp.kind == 5 || fp.kind == 0)) {
              spawnParticle(fp.x, fp.y, fp.z, fp.vx * 0.4, std::max(0.5, fp.vy * 0.3), fp.vz * 0.4,
                            2.8, 3.6, 0.0, 0, 1, fp.id + 7500);
            }
          }
        } else if (!fp.grounded) {
          // True Newtonian 6-DOF integration under strict g = 9.81 m/s^2 + venting base-surge wind on light steel sheets!
          double wx_air = 0.0, wz_air = 0.0;
          if (!contained_camouflet_ && vented_ && fp.flat_sheet) {
            const double w_rad = clampV(42.0 * std::exp(-std::max(0.0, blast_age_s_ - t_vent_s_) * 0.65), 0.0, 48.0);
            wx_air = (fp.x / r_xy) * w_rad;
            wz_air = (fp.z / r_xy) * w_rad;
          }
          const double min_h = std::max(0.18, std::min({fp.hx, fp.hy, fp.hz}));
          const double floor_y = surf_y + min_h;
          bool newly_g = false;
          stepUndergroundBallisticBody(fp.x, fp.y, fp.z, fp.vx, fp.vy, fp.vz,
                                       fp.rx, fp.ry, fp.rz, fp.wx, fp.wy, fp.wz,
                                       fp.mass_kg, fp.area_m2, fp.cd, wx_air, wz_air,
                                       floor_y, (fp.kind == 3 ? 0.22 : 0.14),
                                       (fp.kind == 3 ? 0.58 : 0.76), dt, fp.grounded, newly_g);
          if (newly_g && sub == 0 && (fp.kind == 0 || fp.kind == 1 || fp.kind == 4 || fp.kind == 5)) {
            spawnParticle(fp.x, floor_y + 0.3, fp.z, 0.0, 1.5, 0.0, 2.2, 2.8, 0.0, 0, 1, fp.id + 8100);
          }
        } else {
          // Grounded debris stays seated on the evolving crater/sinkhole terrain surface!
          const double min_h = std::max(0.18, std::min({fp.hx, fp.hy, fp.hz}));
          const double target_y = surf_y + min_h;
          if (fp.y > target_y + 0.45) {
            // If crater/sinkhole drops out further beneath a previously landed piece, wake it back up under gravity!
            fp.grounded = false;
          } else {
            fp.y = target_y;
          }
        }
      }

      // 5. Step Surface Structures (Drilling Derrick if enabled, 2 Concrete Bunkers, 4 Seismic Masts)
      for (auto& st : structs_) {
        const double r = std::max(0.5, std::hypot(st.x, st.z));
        const double surf_y = sampleTerrainY(st.x, st.z);
        if (st.kind == 0) {
          // Drilling derrick right over Ground Zero:
          // - In Cratering shot: thrown upward on the rising dome and topples violently onto crater lip!
          // - In Deep Subsidence shot: rides spall hop, then tilts & sinks straight into the subsidence sinkhole!
          if (!st.collapsed && blast_age_s_ >= t_spall_s_ + 0.08) {
            st.collapsed = true;
            if (!contained_camouflet_) {
              st.vx = -6.5;
              st.vy = 14.5;
              st.vz = -5.5;
              st.wx = 1.6;
              st.wz = 2.1;
            }
          }
          if (contained_camouflet_) {
            st.y = surf_y;
            st.rz = clampV(cur_subsidence_frac_ * 0.62, 0.0, 0.68);
            st.rx = clampV(cur_subsidence_frac_ * 0.35, 0.0, 0.40);
            if (cur_subsidence_frac_ > 0.5) st.swallowed = true;
          } else if (st.collapsed && !st.swallowed) {
            bool newly_g = false;
            stepUndergroundBallisticBody(st.x, st.y, st.z, st.vx, st.vy, st.vz,
                                         st.rx, st.ry, st.rz, st.wx, st.wy, st.wz,
                                         14000.0, 18.0, 1.15, 0.0, 0.0,
                                         surf_y + 0.8, 0.14, 0.75, dt, st.swallowed, newly_g);
          } else if (st.swallowed) {
            st.y = surf_y + 0.8;
          }
        } else {
          // Concrete bunker (kind 1) or Seismic mast (kind 2): shakes & tilts from Rayleigh ground-roll wave!
          st.y = surf_y;
          const double dr = std::abs(r - rayleigh_r_m_);
          if (dr < 14.0 && blast_age_s_ < 3.5) {
            const double pga_loc = clampV((45.0 / std::max(12.0, r)) * std::cbrt(cfg_.yield_tons_tnt / 1000.0), 0.1, 6.0);
            st.damage = std::min(1.0, st.damage + pga_loc * 0.25 * dt);
            const double tilt_target = (st.kind == 2 ? 0.55 : 0.14) * clampV(pga_loc * 0.45, 0.0, 1.0);
            const double dir_x = st.x / r;
            const double dir_z = st.z / r;
            st.rz += (-dir_x * tilt_target - st.rz) * clampV(dt * 4.5, 0.0, 1.0);
            st.rx += (dir_z * tilt_target - st.rx) * clampV(dt * 4.5, 0.0, 1.0);
            if (st.kind == 2 && st.damage > 0.55) st.collapsed = true;
          }
        }
      }

      // 6. Step 14 Genuine DriveSim High+ GLB Trees (Rayleigh seismic shake + radial base-surge wind!)
      for (auto& tr : trees_) {
        const double r = std::max(4.0, std::hypot(tr.x, tr.z));
        const double dr_ray = std::abs(r - rayleigh_r_m_);
        const double dr_surge = (!contained_camouflet_ && vented_) ? std::abs(r - base_surge_r_m_) : 999.0;
        const double wind_surge = (dr_surge < 18.0)
                                      ? clampV((52.0 * std::cbrt(cfg_.yield_tons_tnt / 1000.0) * (42.0 / r)) *
                                               std::exp(-std::max(0.0, blast_age_s_ - t_vent_s_) * 0.42), 0.0, 95.0)
                                      : 0.0;
        const double seis_shake = (dr_ray < 16.0 && blast_age_s_ < 3.5)
                                      ? (18.0 * std::sin(sim_time_s_ * 18.0 + tr.id) * (45.0 / r))
                                      : 0.0;
        const double eff_u = wind_surge + std::abs(seis_shake) * 0.8;
        tr.cur_wind_ms = eff_u;
        tr.flutter_amp += (clampV(eff_u / 45.0, 0.0, 1.4) - tr.flutter_amp) * clampV(dt * 10.0, 0.0, 1.0);

        if (eff_u > 22.0 && tr.leaf_keep > 0.14) {
          const double old_l = tr.leaf_keep;
          tr.leaf_keep = std::max(0.14, tr.leaf_keep - clampV((eff_u - 22.0) / 75.0, 0.0, 2.2) * dt);
          if (sub == 0 && (old_l - tr.leaf_keep) > 0.002) {
            spawnParticle(tr.x, sampleTerrainY(tr.x, tr.z) + tr.height_m * 0.65, tr.z,
                          tr.blast_dir_x * wind_surge * 0.22, 0.6, tr.blast_dir_z * wind_surge * 0.22,
                          0.34, 4.5, 0.0, 4, 2, tr.id + 6100);
          }
        }
        if (tr.failure != TreeFailureState::SnappedMidTrunk) {
          const double q_kpa = 0.5 * kRhoAir0 * wind_surge * wind_surge / 1000.0;
          const double area = 2.0 * tr.crown_radius_m * tr.height_m * 0.58 * (0.35 + 0.65 * tr.leaf_keep);
          const double m_wind = q_kpa * 1000.0 * 0.90 * area * tr.height_m * 0.55 + seis_shake * 14000.0;
          const double m_mor = TreeBlastWave3DSolver::analyticalTimberMorMomentKnm(tr.trunk_diam_m, 56.0) * 1000.0;
          const double k_rot = m_mor * 2.4;
          const double j_rot = std::max(1200.0, 210.0 * tr.height_m * tr.height_m);
          const double acc = (m_wind - k_rot * tr.bend_rad - 0.22 * std::sqrt(k_rot * j_rot) * tr.bend_vel) / j_rot;
          tr.bend_vel += acc * dt;
          tr.bend_rad = clampV(tr.bend_rad + tr.bend_vel * dt, -1.1, 1.2);
          tr.crown_whip_rad = clampV(tr.bend_rad * 0.55 + tr.bend_vel * 0.12, -0.75, 0.85);
          if (std::abs(tr.bend_rad) > 0.12) tr.failure = TreeFailureState::WhippedPlasticLean;
          if (tr.species != TreeSpeciesKind::Shrub && m_wind > m_mor * 1.15 && tr.bend_rad > 0.34) {
            tr.failure = TreeFailureState::SnappedMidTrunk;
            const double snap_y = tr.height_m * tr.snap_height_norm;
            tr.upper_x = tr.x + tr.blast_dir_x * 0.6;
            tr.upper_y = sampleTerrainY(tr.x, tr.z);
            tr.upper_z = tr.z + tr.blast_dir_z * 0.6;
            tr.upper_vx = tr.blast_dir_x * 5.0;
            tr.upper_vy = 0.4;
            tr.upper_vz = tr.blast_dir_z * 5.0;
            tr.upper_rz = tr.bend_rad;
            tr.upper_wz = 1.6;
            tr.bend_rad *= 0.35;
            spawnParticle(tr.x, sampleTerrainY(tr.x, tr.z) + snap_y, tr.z,
                          tr.blast_dir_x * 4.0, 0.8, tr.blast_dir_z * 4.0, 0.58, 6.5, 0.0, 5, 6, tr.id + 6400);
          }
        } else {
          tr.bend_rad *= std::exp(-4.5 * dt);
          if (!tr.upper_grounded) {
            tr.upper_vy -= kGravity * dt;
            tr.upper_x += tr.upper_vx * dt;
            tr.upper_y += tr.upper_vy * dt;
            tr.upper_z += tr.upper_vz * dt;
            tr.upper_rz += tr.upper_wz * dt;
            const double fy = sampleTerrainY(tr.upper_x, tr.upper_z) - tr.height_m * tr.snap_height_norm + 0.6;
            if (tr.upper_y <= fy) {
              tr.upper_y = fy;
              tr.upper_vy = 0.0;
              tr.upper_vx *= 0.25;
              tr.upper_vz *= 0.25;
              tr.upper_grounded = true;
            }
          }
        }
      }

      // 7. Step Dust, Base-Surge, Incandescent Venting Plume & Rock-Chip/Leaf Particles
      for (std::size_t i = 0; i < particles_.size();) {
        auto& p = particles_[i];
        p.age_s += dt;
        if (p.age_s >= p.max_age_s) {
          particles_.erase(particles_.begin() + static_cast<std::ptrdiff_t>(i));
          continue;
        }
        if (p.kind == 0 || p.kind == 1) {
          // Base-surge dust (0) & buoyant thermal venting plume (1)
          p.vx *= std::exp(-0.55 * dt);
          p.vz *= std::exp(-0.55 * dt);
          const double buoy = (p.kind == 1) ? (4.8 * std::exp(-p.age_s * 0.55)) : (0.55 * std::exp(-p.age_s * 0.6) - 0.35);
          p.vy = (p.vy + buoy * dt) * std::exp(-0.75 * dt);
          p.x += p.vx * dt;
          p.y = std::max(sampleTerrainY(p.x, p.z) + 0.4, p.y + p.vy * dt);
          p.z += p.vz * dt;
          p.scale += (p.kind == 1 ? 2.4 : 1.5) * dt;
          p.heat = std::max(0.0, p.heat - 0.55 * dt);
        } else if (p.kind == 2) {
          // Glowing molten embers / sparks: true gravity + air drag
          p.vy -= kGravity * dt;
          p.vx *= std::exp(-1.2 * dt);
          p.vz *= std::exp(-1.2 * dt);
          p.x += p.vx * dt;
          p.y = std::max(sampleTerrainY(p.x, p.z) + 0.1, p.y + p.vy * dt);
          p.z += p.vz * dt;
        } else if (!p.grounded) {
          const double fy = sampleTerrainY(p.x, p.z) + 0.12;
          bool newly_g = false;
          stepUndergroundBallisticBody(p.x, p.y, p.z, p.vx, p.vy, p.vz,
                                       p.rx, p.ry, p.rz, p.wx, p.wy, p.wz,
                                       p.mass_kg, p.area_m2, (p.kind == 4 ? 1.35 : 1.08),
                                       0.0, 0.0, fy, 0.18, 0.72, dt, p.grounded, newly_g);
        }
        ++i;
      }
    }
  }

  if (detonated_) updateTerrainGrid();

  // 8. Aggregate Engineering & Geophysical Telemetry Summary
  int b_air = 0, b_land = 0, chim_fallen = 0;
  for (const auto& blk : blocks_) {
    if (blk.kind == 2) {
      if (blk.launched) ++chim_fallen;
    } else if (blk.active && blk.launched) {
      if (blk.grounded) ++b_land;
      else ++b_air;
    }
  }
  int t_snap = 0;
  for (const auto& tr : trees_) if (tr.failure == TreeFailureState::SnappedMidTrunk) ++t_snap;
  int f_col = 0, f_air = 0, f_cr = 0;
  for (const auto& fp : factory_pieces_) {
    if (fp.detached) {
      ++f_col;
      if (!fp.grounded) ++f_air;
      if (fp.y < -1.0 && fp.kind != 7) ++f_cr;
    }
  }

  const double w_kt = std::max(0.01, cfg_.yield_tons_tnt / 1000.0);
  const double mb = analyticalSeismicMagnitudeMb(cfg_.yield_tons_tnt, cfg_.rock);
  // Empirical underground PPV (m/s) & PGA (g) at r = 45 m (Perret & Bass / Murphy scaling)
  const double rock_c = (cfg_.rock == UndergroundRockType::HardGranite) ? 1.45
                      : (cfg_.rock == UndergroundRockType::LayeredLimestone ? 1.18 : 0.92);
  const double ppv_45 = detonated_ ? clampV(2.8 * rock_c * std::pow(w_kt, 0.62) * (45.0 / std::max(24.0, std::hypot(45.0, cfg_.depth_of_burial_m))), 0.2, 18.0) : 0.0;
  const double pga_45 = detonated_ ? clampV(ppv_45 * 1.15 * (cp / 3000.0), 0.15, 22.0) : 0.0;

  // Compute live peak ejecta rim height
  double max_lip = 0.0;
  if (!contained_camouflet_) {
    for (double d : ejecta_dep_) max_lip = std::max(max_lip, d);
    max_lip += target_lip_m_ * 0.65 * cur_crater_frac_;
  }

  summary_.sim_time_s = sim_time_s_;
  summary_.blast_age_s = blast_age_s_;
  summary_.yield_tons_tnt = cfg_.yield_tons_tnt;
  summary_.depth_of_burial_m = cfg_.depth_of_burial_m;
  summary_.scaled_dob_m_kt13 = scaled_dob_;
  summary_.is_contained_camouflet = contained_camouflet_;
  summary_.cavity_radius_m = cur_cavity_r_m_;
  summary_.cavity_max_radius_m = target_rc_m_;
  summary_.cavity_temp_k = detonated_ ? (300.0 + 3100.0 * std::exp(-blast_age_s_ * 0.32)) : 300.0;
  summary_.p_wave_radius_m = p_wave_r_m_;
  summary_.s_wave_radius_m = s_wave_r_m_;
  summary_.rayleigh_radius_m = rayleigh_r_m_;
  summary_.dome_peak_lift_m = std::max(summary_.dome_peak_lift_m, cur_dome_m_);
  summary_.crater_radius_m = contained_camouflet_ ? (target_ra_m_ * cur_subsidence_frac_) : (target_ra_m_ * cur_crater_frac_);
  summary_.crater_depth_m = contained_camouflet_ ? (target_da_m_ * cur_subsidence_frac_) : (target_da_m_ * cur_crater_frac_);
  summary_.ejecta_lip_height_m = max_lip;
  summary_.chimney_top_y_m = cur_chimney_top_y_;
  summary_.seismic_mb = mb;
  summary_.peak_ground_accel_g = pga_45;
  summary_.peak_particle_vel_ms = ppv_45;
  summary_.base_surge_radius_m = base_surge_r_m_;
  summary_.boulders_total = contained_camouflet_ ? 28 : 140;
  summary_.boulders_airborne = b_air;
  summary_.boulders_landed = b_land;
  summary_.chimney_blocks_fallen = chim_fallen;
  summary_.factory_total = static_cast<int>(factory_pieces_.size());
  summary_.factory_collapsed = f_col;
  summary_.factory_airborne = f_air;
  summary_.factory_in_crater = f_cr;
  summary_.trees_snapped = t_snap;
  summary_.regime_label = contained_camouflet_ ? "DEEP CONTAINED CAMOUFLET & SUBSIDENCE" : "OPTIMUM THROWOUT CRATERING";

  if (!detonated_) {
    summary_.blast_phase = 0;
    summary_.status_label = "SUBSURFACE CHARGE ARMED — DETONATE UNDERGROUND";
  } else if (blast_age_s_ < t_vent_s_) {
    summary_.blast_phase = 1;
    summary_.status_label = "SUBSURFACE CAVITY EXPANSION, P/S SHOCK & SURFACE DOME SWELL";
  } else if (contained_camouflet_) {
    summary_.blast_phase = (cur_subsidence_frac_ < 0.95) ? 3 : 4;
    summary_.status_label = (cur_subsidence_frac_ < 0.95)
                                ? "CONTAINED CHIMNEY COLLAPSE -> SURFACE SUBSIDENCE SINKHOLE"
                                : "SUBSIDENCE SINKHOLE & RUBBLE CHIMNEY STABILIZED";
  } else if (b_air > 8) {
    summary_.blast_phase = 2;
    summary_.status_label = "GAS VENTING, NEWTONIAN BOULDER EJECTA CURTAIN & BASE SURGE";
  } else {
    summary_.blast_phase = 4;
    summary_.status_label = "CRATER EXCAVATED — BOULDER RIM & FALLBACK RUBBLE SETTLED";
  }

  return summary_;
}

std::string UndergroundBlast3DSolver::statusJson() const {
  char buf[900];
  std::snprintf(
      buf, sizeof(buf),
      "{\"preset\":\"%s\",\"rock\":\"%s\",\"fac\":\"%s\",\"t\":%.3f,\"y\":%.0f,\"dob\":%.1f,\"sdob\":%.1f,"
      "\"cont\":%d,\"rc\":%.1f,\"rcmax\":%.1f,\"tk\":%.0f,\"rp\":%.1f,\"rs\":%.1f,\"rr\":%.1f,"
      "\"dome\":%.1f,\"cra\":%.1f,\"cda\":%.1f,\"lip\":%.1f,\"chimy\":%.1f,\"mb\":%.2f,"
      "\"pga\":%.2f,\"ppv\":%.2f,\"bsr\":%.1f,\"btot\":%d,\"bair\":%d,\"bland\":%d,"
      "\"chblk\":%d,\"ftot\":%d,\"fcol\":%d,\"fair\":%d,\"fcr\":%d,\"tsnap\":%d,\"ph\":%d,\"reg\":\"%s\",\"st\":\"%s\"}",
      undergroundBlastPresetLabel(cfg_.preset), undergroundRockTypeLabel(cfg_.rock),
      undergroundFacilityKindLabel(cfg_.facility),
      summary_.blast_age_s, summary_.yield_tons_tnt, summary_.depth_of_burial_m, summary_.scaled_dob_m_kt13,
      summary_.is_contained_camouflet ? 1 : 0,
      summary_.cavity_radius_m, summary_.cavity_max_radius_m, summary_.cavity_temp_k,
      summary_.p_wave_radius_m, summary_.s_wave_radius_m, summary_.rayleigh_radius_m,
      summary_.dome_peak_lift_m, summary_.crater_radius_m, summary_.crater_depth_m,
      summary_.ejecta_lip_height_m, summary_.chimney_top_y_m, summary_.seismic_mb,
      summary_.peak_ground_accel_g, summary_.peak_particle_vel_ms, summary_.base_surge_radius_m,
      summary_.boulders_total, summary_.boulders_airborne, summary_.boulders_landed,
      summary_.chimney_blocks_fallen, summary_.factory_total, summary_.factory_collapsed,
      summary_.factory_airborne, summary_.factory_in_crater, summary_.trees_snapped, summary_.blast_phase,
      summary_.regime_label.c_str(), summary_.status_label.c_str());
  return buf;
}

}  // namespace ms

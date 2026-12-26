// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/rail_derailment_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {

constexpr double kPiR = 3.14159265358979323846;
constexpr double kGravR = 9.81;

}  // namespace

RailDerailScenario parseRailDerailScenario(std::string_view name) noexcept {
  if (name == "thermal_sunkink_buckle" || name == "sunkink" || name == "thermal") {
    return RailDerailScenario::ThermalSunKinkBuckle;
  }
  if (name == "tram_switch_split" || name == "tram" || name == "switch") {
    return RailDerailScenario::TramSwitchSplit;
  }
  if (name == "broken_rail_fatigue" || name == "broken_rail" || name == "fatigue") {
    return RailDerailScenario::BrokenRailFatigue;
  }
  return RailDerailScenario::CurveOverspeedJackknife;
}

double RailDerailment3DSolver::analyticalNadalLimit(double flange_angle_deg, double friction_mu) noexcept {
  const double beta = std::clamp(flange_angle_deg, 55.0, 78.0) * (kPiR / 180.0);
  const double mu = std::clamp(friction_mu, 0.05, 0.65);
  const double tb = std::tan(beta);
  return std::max(0.25, (tb - mu) / (1.0 + mu * tb));
}

double RailDerailment3DSolver::analyticalRailThermalStressMpa(double rail_temp_c, double neutral_temp_c) noexcept {
  // EN 13674-1 R260 / R350HT continuously welded rail: E = 210 GPa, alpha = 11.5e-6 / K
  constexpr double kE_mpa = 210000.0;
  constexpr double kAlpha = 11.5e-6;
  return kE_mpa * kAlpha * (rail_temp_c - neutral_temp_c);
}

double RailDerailment3DSolver::analyticalCurveLateralYq(double speed_kmh, double curve_radius_m,
                                                        double cant_m) noexcept {
  const double v = std::max(0.0, speed_kmh) / 3.6;
  const double r = std::max(45.0, curve_radius_m);
  const double a_cent = (v * v) / r;
  const double a_cant = kGravR * (cant_m / 1.50);
  const double a_net = std::max(0.0, a_cent - a_cant);
  // Dynamic flange-guidance surge factor (~2.35x steady-state cant deficiency on sudden transition entry)
  return (a_net / kGravR) * 2.35;
}

RailDerailment3DSolver::RailDerailment3DSolver(const RailDerailConfig& cfg) {
  configure(cfg);
}

void RailDerailment3DSolver::configure(const RailDerailConfig& cfg) {
  cfg_ = cfg;
  cfg_.speed_kmh = std::clamp(cfg_.speed_kmh, 45.0, 130.0);
  cfg_.rail_temp_c = std::clamp(cfg_.rail_temp_c, 10.0, 72.0);
  cfg_.curve_radius_m = std::clamp(cfg_.curve_radius_m, 80.0, 450.0);
  cfg_.wheel_friction = std::clamp(cfg_.wheel_friction, 0.18, 0.45);
  reset();
}

double RailDerailment3DSolver::nextRand() noexcept {
  rng_ ^= rng_ << 13u;
  rng_ ^= rng_ >> 17u;
  rng_ ^= rng_ << 5u;
  return static_cast<double>(rng_ & 0x00FFFFFFu) / static_cast<double>(0x01000000u);
}

double RailDerailment3DSolver::trackNominalZ(double x) const noexcept {
  if (cfg_.scenario == RailDerailScenario::CurveOverspeedJackknife) {
    // Straight entry for x <= -6 m, smooth parabolic curve sweeping toward -Z (viewer-left bend, outward centrifugal push toward +Z!)
    if (x <= -6.0) return 0.0;
    const double dx = x + 6.0;
    const double inv_2r = 1.0 / (2.0 * std::max(85.0, cfg_.curve_radius_m));
    return -inv_2r * dx * dx;
  }
  return 0.0;
}

double RailDerailment3DSolver::trackNominalYaw(double x) const noexcept {
  const double dz = trackNominalZ(x + 0.15) - trackNominalZ(x - 0.15);
  return std::atan2(-dz, 0.30);  // Yaw around +Y: positive yaw turns +X nose toward -Z
}

int RailDerailment3DSolver::stationIndexForX(double x) const noexcept {
  const double t = (x - kTrackMinX) / (kTrackMaxX - kTrackMinX);
  return std::clamp(static_cast<int>(std::round(t * static_cast<double>(kRailStations - 1))),
                    0, kRailStations - 1);
}

void RailDerailment3DSolver::reset() {
  time_s_ = 0.0;
  emit_accum_ = 0.0;
  rng_ = 0x54D3A119u + static_cast<std::uint32_t>(cfg_.scenario) * 8191u;
  particles_.clear();
  particles_.reserve(720);

  derail_x_ = (cfg_.scenario == RailDerailScenario::ThermalSunKinkBuckle) ? 1.5
            : (cfg_.scenario == RailDerailScenario::TramSwitchSplit)      ? 0.5
            : (cfg_.scenario == RailDerailScenario::BrokenRailFatigue)    ? 2.0
                                                                          : -0.8;

  // 1. Initialize 68 S54 Rail Track Stations (with pre-formed thermal sun-kink or brittle fatigue crack!)
  stations_.clear();
  stations_.reserve(kRailStations);
  const double sigma_th = analyticalRailThermalStressMpa(cfg_.rail_temp_c);
  for (int i = 0; i < kRailStations; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kRailStations - 1);
    const double x = kTrackMinX + u * (kTrackMaxX - kTrackMinX);
    RailTrackStation st{};
    st.x = x;
    st.z_center = trackNominalZ(x);
    st.yaw_center = trackNominalYaw(x);
    if (cfg_.scenario == RailDerailScenario::ThermalSunKinkBuckle && sigma_th > 65.0) {
      // Classic Euler/Kerr sinusoidal S-shaped thermal track buckle localized over 10 m span!
      const double dx = x - derail_x_;
      if (std::abs(dx) < 6.8) {
        const double env = std::exp(-(dx * dx) / 11.0);
        const double amp = std::clamp(0.45 + 0.0085 * (sigma_th - 65.0), 0.45, 0.96);
        const double kink = amp * env * std::sin(dx * 0.62 + 0.75);
        st.dz_left = kink;
        st.dz_right = kink * 1.06;
        st.plastic_strain = std::clamp(std::abs(kink) * 0.72, 0.0, 0.78);
      }
    } else if (cfg_.scenario == RailDerailScenario::BrokenRailFatigue) {
      if (std::abs(x - derail_x_) < 0.65) {
        st.fractured = true;
        st.dz_right = 0.14;
        st.dy_right = -0.06;
        st.plastic_strain = 0.85;
      }
    }
    stations_.push_back(st);
  }

  // 2. Initialize 64 B70 Prestressed Concrete Sleepers lining the ballast embankment
  sleepers_.clear();
  sleepers_.reserve(kNumSleepers);
  for (int i = 0; i < kNumSleepers; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kNumSleepers - 1);
    const double x = -28.0 + u * 62.0;
    ConcreteSleeperState sl{};
    sl.x = x;
    sl.y = 0.08;
    const int si = stationIndexForX(x);
    sl.z = stations_[si].z_center + 0.5 * (stations_[si].dz_left + stations_[si].dz_right);
    sl.yaw = stations_[si].yaw_center;
    sleepers_.push_back(sl);
  }

  // 3. Initialize 5 Trackside 15 kV / 750 V Steel Catenary Portal Masts + 48 Dynamic Contact Wire Nodes!
  masts_.clear();
  const double mx_list[5] = {-16.0, -5.0, +6.5, +16.5, +26.5};
  for (int i = 0; i < 5; ++i) {
    CatenaryMastState m{};
    m.x = mx_list[i];
    // Place masts along outer (+Z) shoulder so a derailing/jackknifing consist dramatically clips Mast #2 (+6.5) or #3 (+16.5)!
    const double z_nom = trackNominalZ(m.x);
    m.z = z_nom + ((i == 2 || i == 3) ? 2.85 : -3.25);
    m.height_m = 6.4;
    masts_.push_back(m);
  }
  wire_nodes_.clear();
  wire_nodes_.reserve(48);
  for (int i = 0; i < 48; ++i) {
    const double u = static_cast<double>(i) / 47.0;
    const double x = -24.0 + u * 56.0;
    CatenaryWireNode wn{};
    wn.x = x;
    wn.y = 5.45;
    wn.z = trackNominalZ(x);
    wire_nodes_.push_back(wn);
  }

  // 4. Glass & Steel Station Platform Canopy (key strike target in TramSwitchSplit & CurveOverspeed!)
  canopy_ = {};
  canopy_.x = (cfg_.scenario == RailDerailScenario::TramSwitchSplit) ? 9.8 : 14.2;
  canopy_.z = trackNominalZ(canopy_.x) + ((cfg_.scenario == RailDerailScenario::TramSwitchSplit) ? 3.55 : 4.55);

  // 5. Initialize 3-Car Articulated Rail / Low-Floor Tram Consist approaching along +X!
  cars_.clear();
  const double v0 = cfg_.speed_kmh / 3.6;
  const double spacing = 11.15;  // 10.4 m car body + 0.75 m articulated rubber bellows joint
  for (int i = 0; i < 3; ++i) {
    RailCarState3D c{};
    c.id = i;
    c.x = -8.5 - static_cast<double>(i) * spacing;
    c.y = 0.0;
    c.z = trackNominalZ(c.x);
    c.yaw_rad = trackNominalYaw(c.x);
    c.vx = v0;
    c.vz = 0.0;
    cars_.push_back(c);
  }

  summary_ = {};
  summary_.lead_speed_kmh = cfg_.speed_kmh;
  summary_.nadal_limit = analyticalNadalLimit(70.0, cfg_.wheel_friction);
  summary_.nadal_yq_ratio = analyticalCurveLateralYq(cfg_.speed_kmh, cfg_.curve_radius_m);
  summary_.thermal_stress_mpa = sigma_th;
  for (const auto& st : stations_) {
    summary_.max_rail_buckle_m = std::max(summary_.max_rail_buckle_m,
                                          std::max(std::abs(st.dz_left), std::abs(st.dz_right)));
  }
  summary_.outcome = "CONSIST READY ON S54 TRACK";
}

void RailDerailment3DSolver::launch() {
  if (time_s_ > 0.05 || summary_.derailed) reset();
  summary_.launched = true;
  summary_.outcome = "CONSIST ENTERING HAZARD ZONE";
}

void RailDerailment3DSolver::spawnBallastAndSparks(double x, double y, double z,
                                                   double vx_car, double vz_car,
                                                   int n_ballast, int n_sparks) {
  auto allocSlot = [&]() -> RailDebrisParticle3D* {
    if (particles_.size() < 720u) {
      particles_.push_back(RailDebrisParticle3D{});
      return &particles_.back();
    }
    for (auto& p : particles_) {
      if (!p.active) return &p;
    }
    return nullptr;
  };
  for (int i = 0; i < n_ballast; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    RailDebrisParticle3D p{};
    p.x = x + (nextRand() - 0.5) * 1.8;
    p.y = std::max(0.12, y + nextRand() * 0.35);
    p.z = z + (nextRand() - 0.5) * 1.5;
    p.vx = vx_car * (0.25 + 0.45 * nextRand()) + (nextRand() - 0.5) * 7.5;
    p.vy = 2.6 + 5.4 * nextRand();
    p.vz = vz_car * 0.5 + (nextRand() - 0.5) * 9.5;
    p.rx = nextRand() * 6.28; p.ry = nextRand() * 6.28; p.rz = nextRand() * 6.28;
    p.scale = 0.065 + 0.075 * nextRand();
    p.max_age_s = 2.4 + 1.2 * nextRand();
    p.kind = 0;
    p.color_hex = (i % 3 == 0) ? 0x57534eu : ((i % 2 == 0) ? 0x78716cu : 0x44403cu);
    p.active = true;
    *slot = p;
  }
  for (int i = 0; i < n_sparks; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    RailDebrisParticle3D p{};
    p.x = x + (nextRand() - 0.5) * 1.4;
    p.y = std::max(0.18, y + 0.12 + nextRand() * 0.25);
    p.z = z + (nextRand() - 0.5) * 1.2;
    p.vx = vx_car * 0.35 - 4.0 - 9.0 * nextRand();
    p.vy = 1.4 + 5.2 * nextRand();
    p.vz = vz_car * 0.4 + (nextRand() - 0.5) * 10.5;
    p.scale = 0.12 + 0.10 * nextRand();
    p.max_age_s = 0.55 + 0.45 * nextRand();
    p.kind = 1;
    p.color_hex = (i % 2 == 0) ? 0xfef08au : 0xf97316u;
    p.active = true;
    *slot = p;
  }
}

void RailDerailment3DSolver::spawnElectricArcBurst(double x, double y, double z, int count) {
  for (int i = 0; i < count; ++i) {
    RailDebrisParticle3D* slot = nullptr;
    if (particles_.size() < 720u) {
      particles_.push_back(RailDebrisParticle3D{});
      slot = &particles_.back();
    } else {
      for (auto& p : particles_) {
        if (!p.active) { slot = &p; break; }
      }
    }
    if (!slot) break;
    const double th = nextRand() * 2.0 * kPiR;
    const double el = (nextRand() - 0.35) * kPiR;
    const double spd = 5.5 + 14.5 * nextRand();
    RailDebrisParticle3D p{};
    p.x = x + (nextRand() - 0.5) * 0.5;
    p.y = y + (nextRand() - 0.5) * 0.5;
    p.z = z + (nextRand() - 0.5) * 0.5;
    p.vx = std::cos(th) * std::cos(el) * spd;
    p.vy = std::sin(el) * spd + 2.5;
    p.vz = std::sin(th) * std::cos(el) * spd;
    p.scale = 0.14 + 0.16 * nextRand();
    p.max_age_s = 0.75 + 0.55 * nextRand();
    p.kind = 2;
    p.color_hex = (i % 3 == 0) ? 0xe0f2feu : ((i % 2 == 0) ? 0x38bdf8u : 0xffffffu);
    p.active = true;
    *slot = p;
  }
}

void RailDerailment3DSolver::spawnGlassBurst(double x, double y, double z,
                                             double vx, double vz, int count) {
  for (int i = 0; i < count; ++i) {
    RailDebrisParticle3D* slot = nullptr;
    if (particles_.size() < 720u) {
      particles_.push_back(RailDebrisParticle3D{});
      slot = &particles_.back();
    } else {
      for (auto& p : particles_) {
        if (!p.active) { slot = &p; break; }
      }
    }
    if (!slot) break;
    RailDebrisParticle3D p{};
    p.x = x + (nextRand() - 0.5) * 2.4;
    p.y = y + (nextRand() - 0.3) * 1.1;
    p.z = z + (nextRand() - 0.5) * 0.9;
    p.vx = vx * 0.35 + (nextRand() - 0.5) * 7.0;
    p.vy = 1.6 + 4.2 * nextRand();
    p.vz = vz * 0.45 + (nextRand() - 0.5) * 7.5;
    p.rx = nextRand() * 6.28; p.ry = nextRand() * 6.28; p.rz = nextRand() * 6.28;
    p.scale = 0.08 + 0.09 * nextRand();
    p.max_age_s = 3.2;
    p.kind = 4;
    p.color_hex = (i % 2 == 0) ? 0xdbeafeu : 0xbae6fdu;
    p.active = true;
    *slot = p;
  }
}

void RailDerailment3DSolver::spawnDustPuff(double x, double y, double z,
                                           double vx, double vz, int count) {
  for (int i = 0; i < count; ++i) {
    RailDebrisParticle3D* slot = nullptr;
    if (particles_.size() < 720u) {
      particles_.push_back(RailDebrisParticle3D{});
      slot = &particles_.back();
    } else {
      for (auto& p : particles_) {
        if (!p.active) { slot = &p; break; }
      }
    }
    if (!slot) break;
    RailDebrisParticle3D p{};
    p.x = x + (nextRand() - 0.5) * 2.6;
    p.y = std::max(0.28, y + 0.3 + nextRand() * 0.65);
    p.z = z + (nextRand() - 0.5) * 2.0;
    p.vx = vx * 0.18 + (nextRand() - 0.5) * 3.2;
    p.vy = 1.2 + 2.6 * nextRand();
    p.vz = vz * 0.22 + (nextRand() - 0.5) * 4.0;
    p.scale = 0.55 + 0.55 * nextRand();
    p.max_age_s = 2.6 + 1.2 * nextRand();
    p.kind = 3;
    p.color_hex = (i % 2 == 0) ? 0x9ca3afu : 0x78716cu;
    p.active = true;
    *slot = p;
  }
}

RailDerailSummary RailDerailment3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.032);
  if (!summary_.launched || dt <= 0.0) return summary_;

  time_s_ += dt;
  summary_.sim_time_s = time_s_;
  summary_.arc_flash_intensity *= std::exp(-3.4 * dt);

  const double nadal_lim = analyticalNadalLimit(70.0, cfg_.wheel_friction);
  const double yq_cur = analyticalCurveLateralYq(
      std::hypot(cars_[0].vx, cars_[0].vz) * 3.6, cfg_.curve_radius_m);
  summary_.nadal_limit = nadal_lim;
  if (!summary_.derailed) summary_.nadal_yq_ratio = yq_cur;

  // 1. Check Derailment Trigger Conditions per Engineering Scenario!
  auto& lead = cars_[0];
  if (!lead.derailed && lead.x >= derail_x_) {
    bool should_derail = false;
    if (cfg_.scenario == RailDerailScenario::CurveOverspeedJackknife) {
      should_derail = (yq_cur >= nadal_lim * 0.85) || (cfg_.speed_kmh >= 72.0);
    } else if (cfg_.scenario == RailDerailScenario::ThermalSunKinkBuckle) {
      should_derail = (summary_.thermal_stress_mpa >= 55.0) || (summary_.max_rail_buckle_m > 0.25);
    } else {
      should_derail = true;  // TramSwitchSplit or BrokenRailFatigue always initiates at frog / crack!
    }
    if (should_derail) {
      lead.derailed = true;
      lead.front_bogie_off = true;
      summary_.derailed = true;
      if (cfg_.scenario == RailDerailScenario::CurveOverspeedJackknife) {
        // Outer wheel climbs S54 flange -> slides violently outward (+Z) & kicks yaw!
        lead.vz += 4.6 + 0.045 * (cfg_.speed_kmh - 70.0);
        lead.vyaw -= 0.72;
        lead.vroll += 0.88;
        lead.vy += 0.95;
        summary_.outcome = "FLANGE CLIMB DERAILMENT -> 3-CAR JACKKNIFE!";
      } else if (cfg_.scenario == RailDerailScenario::ThermalSunKinkBuckle) {
        lead.vz += 5.4;
        lead.vyaw -= 0.95;
        lead.vroll += 1.25;
        lead.vy += 1.45;
        summary_.outcome = "THERMAL SUN-KINK BUCKLE -> BOGIE FLIP & JACKKNIFE!";
      } else if (cfg_.scenario == RailDerailScenario::TramSwitchSplit) {
        // Front bogie stays straight, rear bogie splits onto +Z diverging turnout -> broadside skid into canopy!
        lead.front_bogie_off = false;
        lead.rear_bogie_off = true;
        lead.vz += 3.8;
        lead.vyaw += 0.85;
        lead.vroll += 0.55;
        summary_.outcome = "SWITCH FROG SPLIT -> TRAM BROADSIDE INTO CANOPY!";
      } else {
        // Transverse brittle fatigue break drops lead bogie into crushed granite ballast!
        lead.vz += 3.2;
        lead.vy += 2.25;
        lead.vpitch -= 0.52;
        lead.vyaw -= 0.58;
        lead.vroll += 0.74;
        summary_.outcome = "BROKEN S54 RAIL -> BALLAST DROP & SLEEPER SHEAR!";
      }
      spawnBallastAndSparks(lead.x + 3.0, 0.25, lead.z, lead.vx, lead.vz, 22, 26);
      spawnDustPuff(lead.x + 2.5, 0.35, lead.z, lead.vx, lead.vz, 14);
    }
  }

  // Propagate derailment wave sequentially down Cars 1 & 2 once they cross the kinked zone or coupler yanks them!
  for (std::size_t ci = 1; ci < cars_.size(); ++ci) {
    auto& car = cars_[ci];
    const auto& ahead = cars_[ci - 1];
    if (!car.derailed && summary_.derailed) {
      const double dz_ahead = ahead.z - trackNominalZ(ahead.x);
      if (car.x >= derail_x_ - 1.2 || std::abs(dz_ahead) > 1.35) {
        car.derailed = true;
        car.front_bogie_off = true;
        // Classic accordion alternating-yaw jackknife! Car 0 swings +Z, Car 1 kicks opposite (-Z), Car 2 swings +Z!
        const double zig = (ci % 2 == 1) ? -1.0 : +1.0;
        if (cfg_.scenario == RailDerailScenario::TramSwitchSplit && ci == 1) {
          car.vz += 4.9;   // Center tram section sweeps hard into glass platform canopy (+Z)!
          car.vyaw -= 0.92;
          car.vroll += 0.65;
        } else {
          car.vz += zig * (3.6 + 1.2 * static_cast<double>(ci));
          car.vyaw += zig * 0.95;
          car.vroll -= zig * 0.78;
        }
        car.vy += 0.75;
        if (cfg_.scenario == RailDerailScenario::BrokenRailFatigue && ci == 1) {
          cars_[0].coupler_broken_aft = true;
        }
        spawnBallastAndSparks(car.x + 2.0, 0.22, car.z, car.vx, car.vz, 14, 18);
      }
    }
  }

  // 2. Integrate 6-DOF Articulated Rail Consist (On-Rail Guidance vs Ballast Plowing + Coupler Constraints)
  for (std::size_t ci = 0; ci < cars_.size(); ++ci) {
    auto& c = cars_[ci];
    if (!c.derailed) {
      // Smooth rail-guided kinematics with emergency braking once lead derails
      const double brake = summary_.derailed ? 2.8 : 0.0;
      const double spd = std::max(0.0, std::hypot(c.vx, c.vz) - brake * dt);
      const double tyaw = trackNominalYaw(c.x);
      c.vx = spd * std::cos(tyaw);
      c.vz = -spd * std::sin(tyaw);
      c.x += c.vx * dt;
      c.z = trackNominalZ(c.x);
      c.yaw_rad = tyaw;
      c.y = 0.0;
      c.roll_rad *= std::exp(-6.0 * dt);
      c.pitch_rad *= std::exp(-6.0 * dt);
    } else {
      // Heavy crushed-ballast plowing deceleration (mu_ballast ~ 0.65 -> ~6.4 m/s^2 + sleeper drag!)
      const double spd = std::hypot(c.vx, c.vz);
      const double drag_a = (spd > 0.3) ? (6.8 + 0.06 * spd) : 0.0;
      if (spd > 0.15) {
        const double dec = std::min(spd, drag_a * dt);
        c.vx -= (c.vx / spd) * dec;
        c.vz -= (c.vz / spd) * dec;
      } else {
        c.vx *= 0.85; c.vz *= 0.85;
      }

      // Gravity + bumpy sleeper/ballast bounce + tipping roll torque
      c.vy -= kGravR * dt;
      c.x += c.vx * dt;
      c.y += c.vy * dt;
      c.z += c.vz * dt;
      if (c.y < 0.0) {
        c.y = 0.0;
        if (c.vy < -0.5) {
          c.vy = -c.vy * 0.22;
        } else {
          c.vy = 0.0;
        }
      }

      // Angular dynamics: yaw jackknifing + overturning roll (if roll > 0.38 rad, leans heavily onto ballast!)
      c.vyaw *= std::exp(-2.2 * dt);
      c.yaw_rad = std::clamp(c.yaw_rad + c.vyaw * dt, -1.25, 1.25);

      if (std::abs(c.roll_rad) < 0.36) {
        c.vroll += (-12.0 * c.roll_rad - 3.4 * c.vroll) * dt;
      } else {
        // Overturned onto side shoulder ballast
        c.vroll *= std::exp(-3.0 * dt);
      }
      c.roll_rad = std::clamp(c.roll_rad + c.vroll * dt, -0.78, 0.78);
      c.vpitch += (-18.0 * c.pitch_rad - 5.0 * c.vpitch) * dt;
      c.pitch_rad = std::clamp(c.pitch_rad + c.vpitch * dt, -0.28, 0.28);

      // Continuous plowing of S54 steel rails, B70 concrete sleepers, sparks & dust wake!
      if (spd > 2.2) {
        const int si = stationIndexForX(c.x + 1.8);
        for (int k = std::max(0, si - 2); k <= std::min(kRailStations - 1, si + 2); ++k) {
          auto& st = stations_[k];
          const double w = 1.0 - 0.32 * std::abs(k - si);
          const double lat_push = std::clamp((c.z - st.z_center) * 0.48, -1.35, 1.35);
          st.dz_left += (lat_push * 0.85 - st.dz_left) * std::min(1.0, 5.5 * w * dt);
          st.dz_right += (lat_push * 1.15 - st.dz_right) * std::min(1.0, 6.2 * w * dt);
          st.dy_right = std::clamp(st.dy_right + 0.35 * std::abs(lat_push) * w * dt, -0.08, 0.38);
          st.twist_right = std::clamp(st.twist_right + 1.4 * lat_push * w * dt, -1.1, 1.1);
          st.twist_left = std::clamp(st.twist_left + 0.9 * lat_push * w * dt, -0.85, 0.85);
          st.plastic_strain = std::clamp(st.plastic_strain + 0.85 * std::abs(lat_push) * w * dt, 0.0, 1.0);
        }

        // Shear & flip concrete sleepers directly under the derailed wheelsets!
        for (auto& sl : sleepers_) {
          if (sl.dislodged) continue;
          const double dx = sl.x - (c.x + 2.2);
          const double dz = sl.z - c.z;
          if (std::abs(dx) < 2.2 && std::abs(dz) < 1.85) {
            sl.damaged = true;
            sl.dislodged = true;
            sl.vx = c.vx * 0.22 + (nextRand() - 0.5) * 4.5;
            sl.vy = 1.6 + 3.2 * nextRand();
            sl.vz = c.vz * 0.55 + ((nextRand() > 0.5) ? +3.4 : -3.4);
            sl.vrx = (nextRand() - 0.5) * 8.0;
            sl.vry = (nextRand() - 0.5) * 9.0;
            sl.vrz = (nextRand() - 0.5) * 7.0;
          }
        }
      }
    }
  }

  // 3. Enforce Articulated Coupler Constraints between Car 0-1 and Car 1-2 (creates true physical jackknifing!)
  for (std::size_t ci = 0; ci + 1 < cars_.size(); ++ci) {
    auto& front = cars_[ci];
    auto& rear = cars_[ci + 1];
    if (front.coupler_broken_aft) continue;

    // Rear coupler pin on front car vs front coupler pin on rear car
    const double half_l = 5.55;
    const double fx = front.x - std::cos(front.yaw_rad) * half_l;
    const double fz = front.z + std::sin(front.yaw_rad) * half_l;
    const double rx = rear.x + std::cos(rear.yaw_rad) * half_l;
    const double rz = rear.z - std::sin(rear.yaw_rad) * half_l;
    const double ex = fx - rx;
    const double ez = fz - rz;
    const double dist_err = std::hypot(ex, ez);
    if (dist_err > 1e-4) {
      // Compressive coupler buckling kicks rear car laterally off-axis when lead decelerates sharply!
      const double k_pull = 16.0 * dt;
      if (front.derailed && rear.derailed) {
        front.x -= ex * 0.38; front.z -= ez * 0.38;
        rear.x += ex * 0.38;  rear.z += ez * 0.38;
        rear.vx += ex * k_pull;
        rear.vz += ez * k_pull;
        front.vx -= ex * k_pull * 0.45;
        front.vz -= ez * k_pull * 0.45;
        // Compression torque increases jackknife angle cleanly!
        const double rel_v = (rear.vx - front.vx);
        if (rel_v > 1.0) {
          const double side = (ci == 0) ? -1.0 : +1.0;
          rear.vyaw += side * rel_v * 0.14 * dt;
        }
      } else if (front.derailed && !rear.derailed && dist_err > 0.35) {
        rear.x += ex * 0.45;
        rear.vx = std::min(rear.vx, front.vx + 2.5);
      }
    }
  }

  // 4. Trackside Steel Catenary Portal Mast Impacts -> Plastic Bend, Wire Snap, 18,000 K Arc Flash & Glass Shatter!
  double max_mb = 0.0;
  for (std::size_t mi = 0; mi < masts_.size(); ++mi) {
    auto& m = masts_[mi];
    for (auto& c : cars_) {
      if (!c.derailed) continue;
      const double dx = c.x - m.x;
      const double dz = c.z - m.z;
      if (std::abs(dx) < 5.2 && std::abs(dz) < 2.45) {
        if (!m.struck) {
          m.struck = true;
          m.wire_snapped = true;
          m.vbx += 4.6 + 0.12 * std::abs(c.vx);
          m.vbz += (dz <= 0.0 ? +5.2 : -5.2);
          c.crush_nose_m = std::max(c.crush_nose_m, 0.36);
          c.vx *= 0.72;
          c.vyaw += (dz <= 0.0 ? +0.65 : -0.65);
          if (!c.windshield_cracked) {
            c.windshield_cracked = true;
            summary_.broken_windows += 1;
          }
          if (!c.side_glass_shattered) {
            c.side_glass_shattered = true;
            summary_.broken_windows += 4;
            spawnGlassBurst(c.x + 1.0, 2.0, c.z + 1.25, c.vx, c.vz, 38);
          }
          summary_.catenary_snapped = true;
          summary_.arc_flash_intensity = 1.65;
          summary_.arc_x = m.x;
          summary_.arc_y = 4.65;
          summary_.arc_z = m.z - (m.z > 0.0 ? 1.2 : -1.2);
          spawnElectricArcBurst(summary_.arc_x, summary_.arc_y, summary_.arc_z, 85);
          // Snap nearby dynamic overhead catenary contact wire nodes!
          for (auto& wn : wire_nodes_) {
            if (std::abs(wn.x - m.x) < 12.0) {
              wn.snapped = true;
              wn.vz += (nextRand() - 0.5) * 6.5;
              wn.vy -= 1.5;
            }
          }
        }
      }
    }
    // Elastic-plastic steel H-beam mast yield hinge (permanent bend > 0.07 rad)
    const double ex = m.bend_x_rad - m.plastic_x_rad;
    const double ez = m.bend_z_rad - m.plastic_z_rad;
    m.vbx += (-16.0 * ex - 4.4 * m.vbx) * dt;
    m.vbz += (-16.0 * ez - 4.4 * m.vbz) * dt;
    m.bend_x_rad = std::clamp(m.bend_x_rad + m.vbx * dt, -0.76, 0.76);
    m.bend_z_rad = std::clamp(m.bend_z_rad + m.vbz * dt, -0.76, 0.76);
    if (std::abs(m.bend_x_rad - m.plastic_x_rad) > 0.07) {
      m.plastic_x_rad += (m.bend_x_rad - m.plastic_x_rad) * 0.55;
    }
    if (std::abs(m.bend_z_rad - m.plastic_z_rad) > 0.07) {
      m.plastic_z_rad += (m.bend_z_rad - m.plastic_z_rad) * 0.55;
    }
    max_mb = std::max(max_mb, std::hypot(m.bend_x_rad, m.bend_z_rad) * (180.0 / kPiR));
  }
  summary_.max_mast_bend_deg = max_mb;

  // 5. Glass & Steel Station Platform Canopy Broadside Strike!
  for (auto& c : cars_) {
    if (!c.derailed) continue;
    const double dx = c.x - canopy_.x;
    const double dz = c.z - canopy_.z;
    if (std::abs(dx) < 5.6 && std::abs(dz) < 2.35) {
      if (!canopy_.struck) {
        canopy_.struck = true;
        canopy_.glass_shattered = true;
        canopy_.vbend += 4.2;
        summary_.canopy_struck = true;
        summary_.broken_windows += 6;
        c.side_glass_shattered = true;
        c.windshield_cracked = true;
        c.vx *= 0.76;
        spawnGlassBurst(canopy_.x, 2.35, canopy_.z - 0.8, c.vx, c.vz + 2.5, 58);
        spawnDustPuff(canopy_.x, 1.0, canopy_.z, c.vx, c.vz, 16);
      }
    }
  }
  if (canopy_.struck) {
    canopy_.vbend *= std::exp(-3.2 * dt);
    canopy_.bend_rad = std::clamp(canopy_.bend_rad + canopy_.vbend * dt, 0.0, 0.62);
  }

  // Secondary arc crackle while snapped catenary wire whips across metal tram roof!
  if (summary_.catenary_snapped && summary_.arc_flash_intensity < 0.25 &&
      std::hypot(cars_[0].vx, cars_[0].vz) > 4.0 && nextRand() < 3.5 * dt) {
    summary_.arc_flash_intensity = 1.15;
    summary_.arc_x = cars_[0].x;
    summary_.arc_y = 3.65;
    summary_.arc_z = cars_[0].z;
    spawnElectricArcBurst(summary_.arc_x, summary_.arc_y, summary_.arc_z, 26);
  }

  // Continuous grinding sparks, ballast chunks & dust wake under moving derailed cars
  emit_accum_ += dt * 42.0;
  if (emit_accum_ >= 1.0) {
    emit_accum_ -= 1.0;
    for (const auto& c : cars_) {
      const double spd = std::hypot(c.vx, c.vz);
      if (c.derailed && spd > 2.5) {
        spawnBallastAndSparks(c.x + 2.5, 0.18, c.z, c.vx, c.vz, 3, 5);
        spawnDustPuff(c.x - 1.5, 0.35, c.z, c.vx, c.vz, 2);
      }
    }
  }

  // 6. Integrate Dynamic Snapped Overhead Catenary Wire Nodes!
  for (std::size_t i = 1; i + 1 < wire_nodes_.size(); ++i) {
    auto& wn = wire_nodes_[i];
    if (!wn.snapped) continue;
    wn.vy -= kGravR * 0.72 * dt;
    wn.vz *= std::exp(-1.4 * dt);
    wn.y += wn.vy * dt;
    wn.z += wn.vz * dt;
    // Neighbor elastic smoothing along cable span
    const double avg_y = 0.5 * (wire_nodes_[i - 1].y + wire_nodes_[i + 1].y);
    const double avg_z = 0.5 * (wire_nodes_[i - 1].z + wire_nodes_[i + 1].z);
    wn.y += (avg_y - wn.y) * std::min(1.0, 5.0 * dt);
    wn.z += (avg_z - wn.z) * std::min(1.0, 5.0 * dt);
    if (wn.y < 1.15) {
      wn.y = 1.15;
      wn.vy = -wn.vy * 0.25;
    }
  }

  // 7. Integrate Dislodged B70 Concrete Sleepers
  int n_sheared = 0;
  for (auto& sl : sleepers_) {
    if (sl.damaged) ++n_sheared;
    if (!sl.dislodged) continue;
    sl.vy -= kGravR * dt;
    sl.x += sl.vx * dt;
    sl.y += sl.vy * dt;
    sl.z += sl.vz * dt;
    sl.pitch += sl.vrx * dt;
    sl.yaw += sl.vry * dt;
    sl.roll += sl.vrz * dt;
    if (sl.y < 0.08) {
      sl.y = 0.08;
      sl.vy = -sl.vy * 0.18;
      sl.vx *= 0.62; sl.vz *= 0.62;
      sl.vrx *= 0.55; sl.vry *= 0.55; sl.vrz *= 0.55;
    }
  }

  // 8. Integrate 3D Ballast, Grinding Sparks, Electric Arc Sparks, Dust Plumes & Glass Shards!
  int n_act = 0;
  for (auto& p : particles_) {
    if (!p.active) continue;
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) { p.active = false; continue; }
    if (p.kind == 3) {
      // Volumetric ballast pulverization dust expands & drifts slowly upward
      const double damp = std::exp(-1.55 * dt);
      p.vx *= damp; p.vz *= damp;
      p.vy = p.vy * damp + 0.55 * dt;
      p.scale = std::min(2.4, p.scale + 0.65 * dt);
    } else {
      const double damp = (p.kind == 1 || p.kind == 2) ? std::exp(-1.8 * dt) : std::exp(-0.55 * dt);
      p.vx *= damp;
      p.vy = p.vy * damp - kGravR * dt;
      p.vz *= damp;
      p.rx += 5.5 * dt; p.ry += 4.2 * dt; p.rz += 6.1 * dt;
    }
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
    if (p.y < 0.06) {
      p.y = 0.06;
      p.vy = std::abs(p.vy) * ((p.kind == 1 || p.kind == 2) ? 0.42 : 0.22);
      p.vx *= 0.65; p.vz *= 0.65;
    }
    ++n_act;
  }

  // 9. Update Live Engineering Summary Telemetry
  summary_.lead_speed_kmh = std::hypot(cars_[0].vx, cars_[0].vz) * 3.6;
  summary_.sleepers_sheared = n_sheared;
  summary_.active_particles = n_act;
  int n_der = 0;
  double max_roll = 0.0;
  for (const auto& c : cars_) {
    if (c.derailed) ++n_der;
    max_roll = std::max(max_roll, std::abs(c.roll_rad) * (180.0 / kPiR));
  }
  summary_.cars_derailed = n_der;
  summary_.max_car_roll_deg = max_roll;
  const double jk01 = std::abs(cars_[0].yaw_rad - cars_[1].yaw_rad) * (180.0 / kPiR);
  const double jk12 = std::abs(cars_[1].yaw_rad - cars_[2].yaw_rad) * (180.0 / kPiR);
  summary_.max_jackknife_deg = std::max(summary_.max_jackknife_deg, std::max(jk01, jk12));
  for (const auto& st : stations_) {
    summary_.max_rail_buckle_m = std::max(summary_.max_rail_buckle_m,
                                          std::max(std::abs(st.dz_left), std::abs(st.dz_right)));
  }

  return summary_;
}

RailMeshData RailDerailment3DSolver::buildRailPairMesh() const {
  RailMeshData out{};
  // S54 Vignoles rail cross-section: 6-point extruded ribbon (foot, web, gleaming top running head) x 2 rails!
  constexpr int kProf = 6;
  const double prof_z[kProf] = {-0.062, -0.022, -0.036, +0.036, +0.022, +0.062};
  const double prof_y[kProf] = { 0.000,  0.075,  0.154,  0.154,  0.075,  0.000};
  const float  prof_c[kProf][3] = {
      {0.34f, 0.25f, 0.20f},  // Rusty weathered steel rail foot
      {0.38f, 0.28f, 0.22f},  // Corroded rail web
      {0.80f, 0.84f, 0.88f},  // Polished steel running table edge
      {0.82f, 0.86f, 0.90f},  // Polished steel running table edge
      {0.38f, 0.28f, 0.22f},  // Corroded rail web
      {0.34f, 0.25f, 0.20f},  // Rusty weathered steel rail foot
  };

  for (int rail_side = 0; rail_side < 2; ++rail_side) {
    const double side_sign = (rail_side == 0) ? -1.0 : +1.0;
    const std::uint32_t base_v = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int i = 0; i < kRailStations; ++i) {
      const auto& st = stations_[i];
      const double dz = (rail_side == 0) ? st.dz_left : st.dz_right;
      const double dy = (rail_side == 0) ? st.dy_left : st.dy_right;
      const double tw = (rail_side == 0) ? st.twist_left : st.twist_right;
      const double cz = st.z_center + side_sign * kHalfGaugeM + dz;
      const double cy = 0.14 + dy;
      const double ct = std::cos(tw), stw = std::sin(tw);
      const float eps = static_cast<float>(std::clamp(st.plastic_strain, 0.0, 1.0));
      for (int p = 0; p < kProf; ++p) {
        const double lz = prof_z[p];
        const double ly = prof_y[p];
        const double rz = lz * ct - ly * stw;
        const double ry = lz * stw + ly * ct;
        out.positions.push_back(static_cast<float>(st.x));
        out.positions.push_back(static_cast<float>(cy + ry));
        out.positions.push_back(static_cast<float>(cz + rz));
        out.normals.push_back(0.0f);
        out.normals.push_back(1.0f);
        out.normals.push_back(0.0f);
        // Subtle glowing hot-sheared steel tint where plastic buckle strain peaks!
        const float cr = std::min(1.0f, prof_c[p][0] + 0.42f * eps);
        const float cg = std::max(0.18f, prof_c[p][1] - 0.14f * eps);
        const float cb = std::max(0.12f, prof_c[p][2] - 0.30f * eps);
        out.colors.push_back(cr);
        out.colors.push_back(cg);
        out.colors.push_back(cb);
      }
    }
    for (int i = 0; i + 1 < kRailStations; ++i) {
      // Leave crisp physical fracture gap across broken rail head in BrokenRailFatigue mode!
      if (rail_side == 1 && stations_[i].fractured) continue;
      for (int p = 0; p + 1 < kProf; ++p) {
        const std::uint32_t a = base_v + static_cast<std::uint32_t>(i * kProf + p);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + static_cast<std::uint32_t>(kProf);
        const std::uint32_t d = c + 1u;
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
      }
    }
  }
  return out;
}

std::string RailDerailment3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2)
     << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"lead_speed_kmh\":" << summary_.lead_speed_kmh << ","
     << "\"nadal_yq_ratio\":" << summary_.nadal_yq_ratio << ","
     << "\"nadal_limit\":" << summary_.nadal_limit << ","
     << "\"thermal_stress_mpa\":" << summary_.thermal_stress_mpa << ","
     << "\"max_rail_buckle_m\":" << summary_.max_rail_buckle_m << ","
     << "\"max_jackknife_deg\":" << summary_.max_jackknife_deg << ","
     << "\"max_car_roll_deg\":" << summary_.max_car_roll_deg << ","
     << "\"max_mast_bend_deg\":" << summary_.max_mast_bend_deg << ","
     << "\"arc_flash_intensity\":" << summary_.arc_flash_intensity << ","
     << "\"sleepers_sheared\":" << summary_.sleepers_sheared << ","
     << "\"cars_derailed\":" << summary_.cars_derailed << ","
     << "\"broken_windows\":" << summary_.broken_windows << ","
     << "\"active_particles\":" << summary_.active_particles << ","
     << "\"derailed\":" << (summary_.derailed ? "true" : "false") << ","
     << "\"catenary_snapped\":" << (summary_.catenary_snapped ? "true" : "false") << ","
     << "\"canopy_struck\":" << (summary_.canopy_struck ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

}  // namespace ms

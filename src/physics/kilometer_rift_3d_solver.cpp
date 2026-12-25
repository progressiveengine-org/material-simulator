// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/kilometer_rift_3d_solver.h"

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

/// Unconditionally stable semi-implicit Newtonian 6-DOF rigid-body substep:
///   strict 1.0 * 9.81 m/s^2 gravity + exact quadratic aerodynamic drag + Coulomb dry friction!
void stepRiftNewtonianBody(double& x, double& y, double& z,
                           double& vx, double& vy, double& vz,
                           double& rx, double& ry, double& rz,
                           double& wx, double& wy, double& wz,
                           double mass_kg, double area_m2, double cd,
                           double wind_z, double floor_y,
                           double restitution, double mu_coulomb,
                           double dt, bool& grounded) noexcept {
  if (grounded) return;
  const double m = std::max(1.0, mass_kg);
  const double vy_star = vy - kGravity * dt;
  const double vrx = -vx;
  const double vry = -vy_star;
  const double vrz = wind_z - vz;
  const double vrel = std::sqrt(vrx * vrx + vry * vry + vrz * vrz);
  const double drag_c = (0.5 * kRhoAir0 * cd * area_m2) / m;
  const double inv_damp = 1.0 / (1.0 + drag_c * vrel * dt);

  vx = -vrx * inv_damp;
  vy = -vry * inv_damp;
  vz = wind_z - vrz * inv_damp;

  x += vx * dt;
  y += vy * dt;
  z += vz * dt;

  const double rot_damp = std::exp(-clampV(0.32 * kRhoAir0 * (area_m2 / m), 0.03, 4.5) * dt);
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
      wx *= 0.38; wy *= 0.38; wz *= 0.38;
    } else {
      const double vh = std::hypot(vx, vz);
      if (vh > 1.0e-4) {
        const double dv_fric = std::min(vh, mu_coulomb * kGravity * dt);
        const double sc = (vh - dv_fric) / vh;
        vx *= sc;
        vz *= sc;
      }
    }
    if (std::abs(vy) < 0.45 && std::hypot(vx, vz) < 0.55) {
      vx = vy = vz = 0.0;
      wx = wy = wz = 0.0;
      grounded = true;
    }
  }
}

}  // namespace

RiftBlastTechnique parseRiftBlastTechnique(const std::string& s) noexcept {
  if (s == "tectonic_fault" || s == "fault") return RiftBlastTechnique::TectonicFaultTrigger;
  if (s == "shaped_wedge" || s == "directional") return RiftBlastTechnique::DirectionalShapedWedge;
  if (s == "karst_collapse" || s == "karst") return RiftBlastTechnique::KarstCavernCollapse;
  return RiftBlastTechnique::RowChargeCanal1Km;
}

const char* riftBlastTechniqueLabel(RiftBlastTechnique t) noexcept {
  switch (t) {
    case RiftBlastTechnique::RowChargeCanal1Km: return "row_charge_canal";
    case RiftBlastTechnique::TectonicFaultTrigger: return "tectonic_fault";
    case RiftBlastTechnique::DirectionalShapedWedge: return "shaped_wedge";
    case RiftBlastTechnique::KarstCavernCollapse: return "karst_collapse";
  }
  return "row_charge_canal";
}

double KilometerRift3DSolver::gridXAt(int ix) noexcept {
  const double u = static_cast<double>(ix) / static_cast<double>(kNx - 1);
  return -kHalfX + u * (2.0 * kHalfX);
}

double KilometerRift3DSolver::gridZAt(int iz) noexcept {
  // Clustered stretched Z coordinates: ~4.5 m high resolution right across the 1-km rift chasm!
  const double u = -1.0 + 2.0 * (static_cast<double>(iz) / static_cast<double>(kNz - 1));
  const double au = std::abs(u);
  const double s = (u < 0.0) ? -1.0 : 1.0;
  return s * kHalfZ * (0.34 * au + 0.66 * au * au);
}

double KilometerRift3DSolver::analyticalRiftMagnitudeMw(double total_yield_kt,
                                                        RiftBlastTechnique tech) noexcept {
  const double w_kt = std::max(1.0, total_yield_kt);
  // Base underground blast coupling M_w = 4.1 + 0.72 * log10(W_kt);
  // Triggered pre-stressed tectonic fault releases stored elastic crustal strain (+0.85 M_w)!
  double bonus = 0.0;
  if (tech == RiftBlastTechnique::TectonicFaultTrigger) bonus = 0.85;
  else if (tech == RiftBlastTechnique::DirectionalShapedWedge) bonus = 0.15;
  else if (tech == RiftBlastTechnique::KarstCavernCollapse) bonus = -0.25;
  return 4.10 + 0.72 * std::log10(w_kt) + bonus;
}

KilometerRift3DSolver::KilometerRift3DSolver(const KilometerRiftConfig& cfg) {
  configure(cfg);
}

void KilometerRift3DSolver::configure(const KilometerRiftConfig& cfg) {
  cfg_ = cfg;
  if (cfg_.total_yield_kt <= 0.0) {
    switch (cfg_.technique) {
      case RiftBlastTechnique::RowChargeCanal1Km:
        cfg_.total_yield_kt = 105.0;       // 7 x 15 kt Taiga / Buggy linear array!
        cfg_.target_rift_length_m = 1000.0;
        cfg_.charge_dob_m = 62.0;
        cfg_.zipper_delay_s = 0.15;
        break;
      case RiftBlastTechnique::TectonicFaultTrigger:
        cfg_.total_yield_kt = 50.0;        // 50 kt trigger breaking locked crustal fault!
        cfg_.target_rift_length_m = 1040.0;
        cfg_.charge_dob_m = 82.0;
        cfg_.zipper_delay_s = 0.12;
        break;
      case RiftBlastTechnique::DirectionalShapedWedge:
        cfg_.total_yield_kt = 80.0;        // 80 kt focused V-notch linear shaped charge!
        cfg_.target_rift_length_m = 980.0;
        cfg_.charge_dob_m = 48.0;
        cfg_.zipper_delay_s = 0.08;
        break;
      case RiftBlastTechnique::KarstCavernCollapse:
        cfg_.total_yield_kt = 25.0;        // 25 kt guided underground shock unzipping 1 km cave!
        cfg_.target_rift_length_m = 960.0;
        cfg_.charge_dob_m = 58.0;
        cfg_.zipper_delay_s = 0.18;
        break;
    }
  }
  cfg_.total_yield_kt = clampV(cfg_.total_yield_kt, 10.0, 250.0);
  cfg_.target_rift_length_m = clampV(cfg_.target_rift_length_m, 600.0, 1100.0);
  cfg_.charge_dob_m = clampV(cfg_.charge_dob_m, 28.0, 96.0);
  cfg_.zipper_delay_s = clampV(cfg_.zipper_delay_s, 0.0, 0.35);
  buildSite();
  detonate();
}

void KilometerRift3DSolver::setLiveParams(double total_yield_kt, double target_rift_length_m,
                                          double charge_dob_m, double zipper_delay_s) {
  cfg_.total_yield_kt = clampV(total_yield_kt, 10.0, 250.0);
  cfg_.target_rift_length_m = clampV(target_rift_length_m, 600.0, 1100.0);
  cfg_.charge_dob_m = clampV(charge_dob_m, 28.0, 96.0);
  cfg_.zipper_delay_s = clampV(zipper_delay_s, 0.0, 0.35);
  computeParameters();
}

void KilometerRift3DSolver::computeParameters() {
  const double w_scale = std::pow(cfg_.total_yield_kt / 100.0, 1.0 / 3.4);
  switch (cfg_.technique) {
    case RiftBlastTechnique::RowChargeCanal1Km:
      // Nordyke row-charge enhancement (+28% linear excavation width/depth)
      target_width_m_ = clampV(144.0 * w_scale, 90.0, 195.0);
      target_depth_m_ = clampV(46.0 * w_scale, 28.0, 66.0);
      target_ridge_m_ = clampV(14.5 * w_scale, 7.5, 22.0);
      target_scarp_m_ = 0.0;
      phys_rupture_speed_ms_ = (cfg_.zipper_delay_s > 0.01) ? (145.0 / cfg_.zipper_delay_s) : 4500.0;
      break;
    case RiftBlastTechnique::TectonicFaultTrigger:
      // Tectonic crustal unzipping: narrower, deeper zigzag canyon + permanent 11.5 m vertical normal-fault drop!
      target_width_m_ = clampV(94.0 * std::pow(cfg_.total_yield_kt / 50.0, 0.20), 65.0, 130.0);
      target_depth_m_ = clampV(60.0 * std::pow(cfg_.total_yield_kt / 50.0, 0.18), 42.0, 78.0);
      target_ridge_m_ = 3.2;  // Minimal ejecta rim — pure tectonic rift & scarp!
      target_scarp_m_ = clampV(11.5 * std::pow(cfg_.total_yield_kt / 50.0, 0.18), 7.5, 16.0);
      phys_rupture_speed_ms_ = 2650.0;  // 0.82 * c_S sub-Rayleigh dynamic rupture speed!
      break;
    case RiftBlastTechnique::DirectionalShapedWedge:
      // Focused linear shaped-charge V-gorge: steep walls, high symmetrical lateral throwout ridges!
      target_width_m_ = clampV(108.0 * w_scale, 74.0, 155.0);
      target_depth_m_ = clampV(54.0 * w_scale, 34.0, 74.0);
      target_ridge_m_ = clampV(16.5 * w_scale, 9.0, 24.0);
      target_scarp_m_ = 0.0;
      phys_rupture_speed_ms_ = 6800.0;  // Linear explosive detonation velocity!
      break;
    case RiftBlastTechnique::KarstCavernCollapse:
      // Subterranean 1-km limestone cavern roof collapse: ZERO ejecta rim, steep scalloped collapse gorge!
      target_width_m_ = clampV(92.0 * std::pow(cfg_.total_yield_kt / 25.0, 0.22), 62.0, 130.0);
      target_depth_m_ = clampV(48.0 * std::pow(cfg_.total_yield_kt / 25.0, 0.18), 32.0, 68.0);
      target_ridge_m_ = 0.0;  // Pure inward roof collapse!
      target_scarp_m_ = 0.0;
      phys_rupture_speed_ms_ = 1420.0;  // Guided gallery shock velocity!
      break;
  }
}

double KilometerRift3DSolver::riftCenterZ(double x_m) const noexcept {
  const double xn = x_m / 500.0;
  switch (cfg_.technique) {
    case RiftBlastTechnique::RowChargeCanal1Km:
      return 4.5 * std::sin(xn * 3.8) + 2.2 * std::cos(xn * 9.5);
    case RiftBlastTechnique::TectonicFaultTrigger:
      // Dramatic realistic zigzag crustal fault with en-echelon dogleg bends!
      return 24.0 * std::sin(xn * 4.4 + 0.3) + 11.0 * std::cos(xn * 11.2) + 5.5 * std::sin(xn * 23.0);
    case RiftBlastTechnique::DirectionalShapedWedge:
      // Surgical engineered linear V-gorge!
      return 2.0 * std::sin(xn * 6.0);
    case RiftBlastTechnique::KarstCavernCollapse:
      // Organic sinuous underground limestone river cavern!
      return 18.0 * std::sin(xn * 3.2 - 0.5) + 9.0 * std::sin(xn * 8.4 + 1.1);
  }
  return 0.0;
}

double KilometerRift3DSolver::riftProgressAtX(double x_m) const noexcept {
  const double u = clampV((x_m + kHalfX) / (2.0 * kHalfX), 0.0, 0.9999) * static_cast<double>(kNx - 1);
  const int ix = std::min(kNx - 2, static_cast<int>(u));
  const double f = u - ix;
  return x_prog_[static_cast<std::size_t>(ix)] * (1.0 - f) + x_prog_[static_cast<std::size_t>(ix + 1)] * f;
}

void KilometerRift3DSolver::buildSite() {
  computeParameters();
  terrain_y_.assign(static_cast<std::size_t>(kNx * kNz), 0.0);
  x_prog_.assign(static_cast<std::size_t>(kNx), 0.0);
  x_dome_.assign(static_cast<std::size_t>(kNx), 0.0);
  charges_.clear();
  bodies_.clear();
  trees_.clear();
  particles_.clear();

  sim_time_s_ = 0.0;
  blast_age_s_ = 0.0;
  pipeline_ruptured_ = false;
  p_wave_r_m_ = 0.0;
  dust_tick_ = 0;

  // 1. Subsurface Charge Stations along the 1-Kilometer Rift Axis!
  const double half_L = cfg_.target_rift_length_m * 0.5;
  const int n_chg = (cfg_.technique == RiftBlastTechnique::TectonicFaultTrigger) ? 1 : 7;
  for (int i = 0; i < n_chg; ++i) {
    RiftChargeNode3D c{};
    c.id = i;
    if (n_chg == 1) {
      c.x = 0.0;
      c.detonate_t_s = 0.02;
    } else {
      // Zipper detonation from East (+half_L) -> West (-half_L) across the full 1,000 m line!
      const double frac = static_cast<double>(i) / static_cast<double>(n_chg - 1);
      c.x = half_L * 0.88 - frac * (half_L * 1.76);
      c.detonate_t_s = 0.02 + static_cast<double>(i) * cfg_.zipper_delay_s;
    }
    c.y = -cfg_.charge_dob_m;
    c.z = riftCenterZ(c.x);
    c.yield_kt = cfg_.total_yield_kt / static_cast<double>(n_chg);
    c.cavity_max_r_m = clampV(16.0 * std::cbrt(c.yield_kt), 14.0, 38.0);
    charges_.push_back(c);
  }

  int bid = 0;

  // 2. 180 Faceted 6-DOF Bedrock Megaboulders & Cliff-Slump Slabs along the 1,000 m Rift!
  for (int i = 0; i < 180; ++i) {
    RiftDebrisBody3D b{};
    b.id = bid++;
    const bool is_slump = (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse ||
                           (cfg_.technique == RiftBlastTechnique::TectonicFaultTrigger && i % 2 == 0));
    b.kind = is_slump ? 1 : 0;
    const double frac = (static_cast<double>(i) + 0.5) / 180.0;
    const double bx = half_L * 0.94 - frac * (half_L * 1.88) + 12.0 * hashDet(i * 19 + 3);
    const double side = (i % 2 == 0) ? -1.0 : 1.0;
    const double cz = riftCenterZ(bx);
    const double off_z = side * (6.0 + 28.0 * std::abs(hashDet(i * 23 + 5)));
    b.init_x = bx; b.init_z = cz + off_z; b.init_y = 1.5;
    b.x = b.init_x; b.y = b.init_y; b.z = b.init_z;

    const double sz = (is_slump ? 3.4 : 2.1) + 2.4 * std::abs(hashDet(i * 31 + 7));
    b.hx = sz * (0.85 + 0.35 * std::abs(hashDet(i * 37 + 11)));
    b.hy = sz * (is_slump ? 0.55 : 0.78);
    b.hz = sz * (0.85 + 0.35 * std::abs(hashDet(i * 41 + 13)));
    const double vol = 8.0 * b.hx * b.hy * b.hz * 0.68;
    b.mass_kg = std::max(1800.0, vol * 2450.0);  // Real granite/limestone density (2,450 kg/m^3 -> 2..110 tons!)
    b.area_m2 = 3.2 * std::pow(vol, 2.0 / 3.0);
    b.variant = i % 4;
    b.rx = hashDet(i * 43 + 1) * kPi;
    b.ry = hashDet(i * 47 + 3) * kPi;
    b.rz = hashDet(i * 53 + 5) * kPi;
    b.active = false;
    bodies_.push_back(b);
  }

  // 3. Multi-Span Steel Truss Highway Bridge Crossing Straight Over the Rift at x = +115 m (z in [-112, +112] m)!
  //    10 Deck/Truss Spans (kind 2, 22 m long each) + 8 Concrete Bridge Piers (kind 3) = 18 6-DOF bridge elements!
  const double br_x = 115.0;
  for (int sp = 0; sp < 10; ++sp) {
    RiftDebrisBody3D d{};
    d.id = bid++;
    d.kind = 2;  // Steel truss highway deck span (~95 tons!)
    d.variant = sp % 2;
    d.hx = 7.2; d.hy = 2.6; d.hz = 11.2;
    d.mass_kg = 95000.0; d.area_m2 = 62.0; d.cd = 1.15;
    d.init_x = br_x; d.init_y = 11.0; d.init_z = -101.0 + static_cast<double>(sp) * 22.4;
    d.x = d.init_x; d.y = d.init_y; d.z = d.init_z;
    bodies_.push_back(d);
  }
  for (int pi = 0; pi < 8; ++pi) {
    RiftDebrisBody3D p{};
    p.id = bid++;
    p.kind = 3;  // Reinforced concrete highway pier (~140 tons!)
    p.hx = 5.4; p.hy = 5.5; p.hz = 1.8;
    p.mass_kg = 140000.0; p.area_m2 = 38.0; p.cd = 1.08;
    p.init_x = br_x; p.init_y = 5.2; p.init_z = -78.6 + static_cast<double>(pi) * 22.4;
    p.x = p.init_x; p.y = p.init_y; p.z = p.init_z;
    bodies_.push_back(p);
  }

  // 4. Industrial Oil/Gas Pipeline Crossing Over the Rift at x = -140 m (12 steel pipe sections across z in [-120, +120])!
  const double pipe_x = -140.0;
  for (int si = 0; si < 12; ++si) {
    RiftDebrisBody3D pp{};
    pp.id = bid++;
    pp.kind = 4;
    pp.hx = 1.4; pp.hy = 1.4; pp.hz = 10.2;
    pp.mass_kg = 14500.0; pp.area_m2 = 28.0; pp.cd = 1.18;
    pp.init_x = pipe_x; pp.init_y = 3.2; pp.init_z = -110.0 + static_cast<double>(si) * 20.0;
    pp.x = pp.init_x; pp.y = pp.init_y; pp.z = pp.init_z;
    bodies_.push_back(pp);
  }

  // 5. Industrial Brick Warehouse Depot Sitting Near the Rift Rim (x = +265 m, z = -76 m: 12 brick walls + 6 roof sheets)!
  for (int wi = 0; wi < 12; ++wi) {
    RiftDebrisBody3D w{};
    w.id = bid++;
    w.kind = 5;
    w.hx = 4.2; w.hy = 3.2; w.hz = 0.65;
    w.mass_kg = 16500.0; w.area_m2 = 24.0;
    const int col = wi % 6;
    const int side = wi / 6;
    w.init_x = 242.0 + static_cast<double>(col) * 8.6;
    w.init_y = 3.2;
    w.init_z = (side == 0) ? -66.0 : -86.0;
    w.x = w.init_x; w.y = w.init_y; w.z = w.init_z;
    bodies_.push_back(w);
  }
  for (int ri = 0; ri < 6; ++ri) {
    RiftDebrisBody3D r{};
    r.id = bid++;
    r.kind = 6;
    r.flat_sheet = true;
    r.hx = 4.3; r.hy = 0.18; r.hz = 10.5;
    r.mass_kg = 850.0; r.area_m2 = 85.0; r.cd = 1.24;
    r.init_x = 242.0 + static_cast<double>(ri) * 8.6;
    r.init_y = 7.1;
    r.init_z = -76.0;
    r.x = r.init_x; r.y = r.init_y; r.z = r.init_z;
    bodies_.push_back(r);
  }

  // 6. 8 Steel HV Power Pylons Marching Along the Valley Ridge (z = -118 m & +118 m)
  for (int pi = 0; pi < 8; ++pi) {
    RiftDebrisBody3D pt{};
    pt.id = bid++;
    pt.kind = 7;
    pt.hx = 2.4; pt.hy = 14.0; pt.hz = 2.4;
    pt.mass_kg = 11000.0; pt.area_m2 = 24.0;
    pt.init_x = -380.0 + static_cast<double>(pi % 4) * 255.0;
    pt.init_y = 14.0;
    pt.init_z = (pi < 4) ? -122.0 : 122.0;
    pt.x = pt.init_x; pt.y = pt.init_y; pt.z = pt.init_z;
    bodies_.push_back(pt);
  }

  // 7. 20 Genuine DriveSim High+ CC0 GLB Trees Lining the Valley & Canyon Rims (z <= -65 m & +75..+145 m)
  for (int i = 0; i < 20; ++i) {
    BlastTreeInstance3D tr{};
    tr.id = i;
    tr.species = (i % 5 == 4) ? TreeSpeciesKind::Shrub
                              : ((i % 2 == 0) ? TreeSpeciesKind::Conifer : TreeSpeciesKind::Broadleaf);
    const double tx = -460.0 + static_cast<double>(i % 10) * 102.0 + 18.0 * hashDet(i * 17 + 3);
    const double side = (i < 10) ? -1.0 : 1.0;
    const double tz = riftCenterZ(tx) + side * (78.0 + 48.0 * std::abs(hashDet(i * 23 + 7)));
    tr.x = tx;
    tr.z = tz;
    tr.height_m = (tr.species == TreeSpeciesKind::Shrub) ? 4.5 : (16.0 + 4.5 * std::abs(hashDet(i * 29 + 5)));
    tr.trunk_diam_m = (tr.species == TreeSpeciesKind::Shrub) ? 0.16 : 0.65;
    tr.crown_radius_m = (tr.species == TreeSpeciesKind::Shrub) ? 2.2 : 4.6;
    tr.yaw_rad = static_cast<double>(i) * 1.618;
    tr.blast_dir_x = 0.0;
    tr.blast_dir_z = side;
    tr.snap_height_norm = 0.28 + 0.10 * std::abs(hashDet(i * 19 + 11));
    trees_.push_back(tr);
  }

  updateTerrainGrid();
}

void KilometerRift3DSolver::armIntactTerrain() {
  buildSite();
  detonated_ = false;
  summary_ = {};
  summary_.total_yield_kt = cfg_.total_yield_kt;
  summary_.target_rift_length_m = cfg_.target_rift_length_m;
  summary_.seismic_mw = analyticalRiftMagnitudeMw(cfg_.total_yield_kt, cfg_.technique);
  summary_.charges_total = static_cast<int>(charges_.size());
  summary_.boulders_total = 180;
  summary_.bridge_spans_total = 18;
  summary_.status_label = "1-KM RIFT ARRAY ARMED — DETONATE DIRECTIONAL SEQUENCE";
}

void KilometerRift3DSolver::detonate() {
  buildSite();
  detonated_ = true;
  blast_age_s_ = 0.0;
  summary_.blast_phase = 1;
  summary_.status_label = "DIRECTIONAL 1-KM RIFT INITIATED — UNZIPPING CRUST";
}

double KilometerRift3DSolver::sampleTerrainY(double x_m, double z_m) const noexcept {
  // Subtle natural rolling hills across the 1.2 km highland valley
  const double base_h = 3.2 * std::sin(x_m * 0.0055 + 0.4) * std::cos(z_m * 0.011) +
                        1.4 * std::cos(x_m * 0.014 - z_m * 0.018);
  double h = base_h;
  if (!detonated_) return h;

  const double u = clampV((x_m + kHalfX) / (2.0 * kHalfX), 0.0, 0.9999) * static_cast<double>(kNx - 1);
  const int ix = std::min(kNx - 2, static_cast<int>(u));
  const double fx = u - ix;
  const double prog = x_prog_[static_cast<std::size_t>(ix)] * (1.0 - fx) + x_prog_[static_cast<std::size_t>(ix + 1)] * fx;
  const double dome = x_dome_[static_cast<std::size_t>(ix)] * (1.0 - fx) + x_dome_[static_cast<std::size_t>(ix + 1)] * fx;

  const double cz = riftCenterZ(x_m);
  const double dz = z_m - cz;
  const double adz = std::abs(dz);
  const double half_w = std::max(14.0, target_width_m_ * 0.5);
  // Natural end taper so the 1,000 m canyon terminates in steep rocky headwalls at x = +-half_L!
  const double half_L = cfg_.target_rift_length_m * 0.5;
  const double end_tap = clampV(1.0 - std::pow(std::abs(x_m) / std::max(50.0, half_L * 1.06), 6.0), 0.0, 1.0);
  const double eff_p = prog * end_tap;

  // 1. Transient upward dome heave just before the rift breaches open!
  if (dome > 0.05 && adz < half_w * 1.55) {
    const double dn = adz / (half_w * 1.55);
    h += dome * end_tap * std::pow(std::max(0.0, std::cos(0.5 * kPi * dn)), 1.6);
  }

  // 2. Permanent Tectonic Normal-Fault Vertical Scarp (North side z < cz drops by target_scarp_m_!)
  if (target_scarp_m_ > 0.1 && eff_p > 0.001) {
    const double step_fn = 0.5 * (1.0 - std::tanh(dz / 18.0));
    const double far_fade = std::exp(-std::pow(adz / 220.0, 2.0));
    h -= target_scarp_m_ * eff_p * step_fn * (0.35 + 0.65 * far_fade);
  }

  // 3. Excavated 1-Kilometer Rift Chasm Profile (technique-specific canyon cross-section!)
  if (eff_p > 0.001) {
    const double w_loc = half_w * (0.90 + 0.14 * std::sin(x_m * 0.032) + 0.08 * std::cos(x_m * 0.085));
    const double zn = adz / w_loc;
    if (zn < 1.0) {
      double prof = 0.0;
      if (cfg_.technique == RiftBlastTechnique::DirectionalShapedWedge) {
        // Razor-sharp V-notch granite gorge!
        prof = std::pow(1.0 - zn, 1.15);
      } else if (cfg_.technique == RiftBlastTechnique::TectonicFaultTrigger) {
        // Steep jagged tectonic chasm fissure with deep central throat!
        prof = std::pow(1.0 - zn * zn, 1.85);
      } else if (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse) {
        // Steep-walled flat-bottomed limestone collapse canyon!
        prof = clampV(1.0 - std::pow(zn, 3.2), 0.0, 1.0);
      } else {
        // Buggy / Taiga smooth hyperbolic-parabolic linear canal trough!
        prof = 1.0 - zn * zn;
      }
      h -= target_depth_m_ * eff_p * prof;
    }

    // Twin Parallel Raised Lateral Ejecta Ridges flanking the entire 1 km rift!
    if (target_ridge_m_ > 0.1) {
      const double rn = (zn - 1.16) / 0.42;
      h += target_ridge_m_ * eff_p * std::exp(-rn * rn);
    }
  }

  return h;
}

void KilometerRift3DSolver::updateTerrainGrid() {
  for (int iz = 0; iz < kNz; ++iz) {
    const double z = gridZAt(iz);
    for (int ix = 0; ix < kNx; ++ix) {
      const double x = gridXAt(ix);
      terrain_y_[static_cast<std::size_t>(iz * kNx + ix)] = sampleTerrainY(x, z);
    }
  }
}

void KilometerRift3DSolver::spawnParticle(double x, double y, double z,
                                          double vx, double vy, double vz,
                                          double scale, double life_s, double heat,
                                          int kind, int count, int seed_base) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 1100) particles_.erase(particles_.begin());
    const int sd = seed_base * 83 + k * 41 + static_cast<int>(sim_time_s_ * 100.0);
    RiftParticle3D p{};
    p.x = x + 6.0 * hashDet(sd + 1);
    p.y = y + 3.0 * std::abs(hashDet(sd + 3));
    p.z = z + 5.0 * hashDet(sd + 5);
    p.vx = vx + 6.0 * hashDet(sd + 7);
    p.vy = vy + 5.0 * std::abs(hashDet(sd + 11));
    p.vz = vz + 6.0 * hashDet(sd + 13);
    p.scale = scale * (0.75 + 0.50 * std::abs(hashDet(sd + 17)));
    p.max_age_s = life_s * (0.85 + 0.30 * std::abs(hashDet(sd + 19)));
    p.heat = heat;
    p.kind = kind;
    particles_.push_back(p);
  }
}

KilometerRiftSummary KilometerRift3DSolver::step(double dt_s) {
  const double dt_frame = clampV(dt_s, 1.0e-4, 0.04);
  constexpr int kSub = 4;
  const double dt = dt_frame / static_cast<double>(kSub);
  const double half_L = cfg_.target_rift_length_m * 0.5;

  for (int sub = 0; sub < kSub; ++sub) {
    sim_time_s_ += dt;
    if (!detonated_) continue;
    blast_age_s_ += dt;
    p_wave_r_m_ = blast_age_s_ * 260.0;

    // 1. Trigger Subsurface Charges along the 1-Kilometer Rift!
    for (auto& ch : charges_) {
      if (!ch.detonated && blast_age_s_ >= ch.detonate_t_s) {
        ch.detonated = true;
        if (cfg_.technique != RiftBlastTechnique::KarstCavernCollapse) {
          spawnParticle(ch.x, 4.0, ch.z, 0.0, 42.0, 0.0, 18.0, 4.8, 0.95, 1, 14, ch.id * 97 + 100);
          spawnParticle(ch.x, 2.0, ch.z, 0.0, 32.0, 0.0, 6.0, 2.8, 1.0, 3, 18, ch.id * 97 + 200);
        } else {
          spawnParticle(ch.x, 3.0, ch.z, 0.0, 14.0, 0.0, 20.0, 5.2, 0.0, 0, 14, ch.id * 97 + 300);
        }
      }
      if (ch.detonated) {
        const double age_c = blast_age_s_ - ch.detonate_t_s;
        ch.cavity_r_m = ch.cavity_max_r_m * (1.0 - std::exp(-age_c / 0.28));
        ch.temp_k = 300.0 + 3200.0 * std::exp(-age_c * 0.28);
      }
    }

    // 2. Advance Longitudinal Unzipping Progress x_prog_[ix] & Transient Dome Heave x_dome_[ix] along the 1-km Line!
    const double dome_peak = (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse)
                                 ? 0.0
                                 : ((cfg_.technique == RiftBlastTechnique::TectonicFaultTrigger) ? 8.5 : 22.0);
    for (int ix = 0; ix < kNx; ++ix) {
      const double x = gridXAt(ix);
      if (std::abs(x) > half_L * 1.06) continue;
      // Arrival time at x depends on technique:
      // - Fault Trigger: bilateral dynamic rupture radiating outward from x = 0!
      // - Row-Charge / Shaped-Wedge / Karst: East (+half_L) -> West (-half_L) zipper wave!
      double t_arr = 0.05;
      if (cfg_.technique == RiftBlastTechnique::TectonicFaultTrigger) {
        const double v_vis = 310.0;  // Unzips 500 m bilaterally in ~1.6 s!
        t_arr = 0.08 + std::abs(x) / v_vis;
      } else {
        const double frac_ew = clampV((half_L - x) / std::max(100.0, cfg_.target_rift_length_m), 0.0, 1.0);
        const double total_zip = std::max(0.18, cfg_.zipper_delay_s * 6.0);
        t_arr = 0.04 + frac_ew * total_zip;
      }

      if (blast_age_s_ >= t_arr) {
        const double tl = blast_age_s_ - t_arr;
        if (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse) {
          // Pure downward roof collapse — zero upward dome!
          const double u = clampV(tl / 0.85, 0.0, 1.0);
          x_prog_[static_cast<std::size_t>(ix)] = u * u * (3.0 - 2.0 * u);
          x_dome_[static_cast<std::size_t>(ix)] = 0.0;
        } else {
          const double t_vent = 0.36;
          if (tl < t_vent) {
            x_dome_[static_cast<std::size_t>(ix)] = dome_peak * std::sin(0.5 * kPi * (tl / t_vent));
          } else {
            const double tv = tl - t_vent;
            x_dome_[static_cast<std::size_t>(ix)] = dome_peak * std::exp(-tv * 4.5);
            const double u = clampV(tv / 0.80, 0.0, 1.0);
            x_prog_[static_cast<std::size_t>(ix)] = u * (2.0 - u);
          }
        }
      }
    }

    // Continuous lateral dust curtains rising along active unzipping segments!
    if (sub == 0 && blast_age_s_ < 4.5) {
      ++dust_tick_;
      for (int k = 0; k < 3; ++k) {
        const double sx = hashDet(dust_tick_ * 37 + k * 19) * half_L * 0.92;
        const double pr = riftProgressAtX(sx);
        if (pr > 0.08 && pr < 0.97) {
          const double cz = riftCenterZ(sx);
          const double side = (k % 2 == 0) ? -1.0 : 1.0;
          const double lat_v = (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse) ? 6.0 : 28.0;
          const double up_v = (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse) ? 14.0 : 32.0;
          const double heat = (cfg_.technique == RiftBlastTechnique::KarstCavernCollapse) ? 0.0 : 0.45 * (1.0 - pr);
          spawnParticle(sx, 2.0, cz + side * 18.0, 0.0, up_v, side * lat_v, 22.0, 4.6, heat, 0, 1, dust_tick_ * 17 + k);
        }
      }
    }

    // 3. Step ALL 6-DOF Megaboulders, Steel Truss Bridge, Pipeline, Brick Depot & HV Pylons!
    for (auto& b : bodies_) {
      const double pr = riftProgressAtX(b.x);
      const double cz = riftCenterZ(b.x);
      const double dz = b.z - cz;
      const double adz = std::abs(dz);
      const double side = (dz >= 0.0) ? 1.0 : -1.0;
      const double surf_y = sampleTerrainY(b.x, b.z);

      if (b.kind == 0 || b.kind == 1) {
        // Bedrock megaboulder (0) or cliff-slump slab (1)
        if (!b.detached && pr > 0.14) {
          b.active = true;
          b.detached = true;
          b.y = surf_y + b.hy + 1.0;
          if (b.kind == 1) {
            // Cliff-edge rockslide / karst collapse slab: tumbles INWARD straight down into the opening canyon!
            b.vx = 2.0 * hashDet(b.id * 17 + 1);
            b.vy = -1.5;
            b.vz = -side * (4.0 + 6.0 * std::abs(hashDet(b.id * 23 + 3)));
          } else {
            // Focused lateral throwout ejecta curtain perpendicular (+-Z) to the 1-km rift!
            const double m_fac = clampV(std::pow(16000.0 / std::max(1800.0, b.mass_kg), 0.18), 0.65, 1.30);
            const double v_lat = (cfg_.technique == RiftBlastTechnique::DirectionalShapedWedge ? 34.0 : 27.0) * m_fac *
                                 (0.75 + 0.45 * std::abs(hashDet(b.id * 29 + 5)));
            const double v_up = (24.0 + 16.0 * std::abs(hashDet(b.id * 31 + 7))) * m_fac;
            b.vx = 4.0 * hashDet(b.id * 17 + 1);
            b.vy = clampV(v_up, 12.0, 38.0);
            b.vz = side * clampV(v_lat, 14.0, 44.0);
          }
          b.wx = 2.6 * hashDet(b.id * 37 + 11);
          b.wy = 2.2 * hashDet(b.id * 41 + 13);
          b.wz = 2.8 * hashDet(b.id * 43 + 17);
        }
        if (b.detached && !b.grounded) {
          const double fy = surf_y + b.hy * 0.72;
          stepRiftNewtonianBody(b.x, b.y, b.z, b.vx, b.vy, b.vz, b.rx, b.ry, b.rz,
                                b.wx, b.wy, b.wz, b.mass_kg, b.area_m2, b.cd,
                                0.0, fy, 0.15, 0.78, dt, b.grounded);
        } else if (b.grounded) {
          const double fy = surf_y + b.hy * 0.72;
          if (b.y > fy + 1.0) b.grounded = false;
          else b.y = fy;
        }
      } else {
        // Surface Infrastructure: Highway Bridge (2/3), Oil/Gas Pipeline (4), Brick Depot (5/6), HV Pylons (7)
        if (!b.detached) {
          b.y = b.init_y + surf_y;
          const bool inside_rift = (pr > 0.12 && adz < target_width_m_ * 0.62);
          const bool rim_shake = (pr > 0.25 && adz < target_width_m_ * 0.92 && (b.kind == 5 || b.kind == 6 || b.kind == 7));
          if (inside_rift || rim_shake) {
            b.detached = true;
            if (b.kind == 4) {
              pipeline_ruptured_ = true;
              if (sub == 0) spawnParticle(b.x, b.y + 2.0, b.z, 0.0, 26.0, side * 8.0, 14.0, 5.2, 1.0, 2, 10, b.id + 5000);
            }
            const bool violent_heave = (cfg_.technique != RiftBlastTechnique::KarstCavernCollapse &&
                                        cfg_.technique != RiftBlastTechnique::TectonicFaultTrigger && adz < target_width_m_ * 0.45);
            const double m_fac = clampV(std::pow(18000.0 / std::max(800.0, b.mass_kg), 0.22), 0.35, 1.55);
            b.vx = 2.0 * hashDet(b.id * 19 + 1);
            b.vy = violent_heave ? (10.5 * m_fac) : -0.6;
            b.vz = (violent_heave ? (side * 8.5 * m_fac) : (-side * 2.5));
            b.wx = 1.4 * m_fac * hashDet(b.id * 29 + 3);
            b.wy = 0.8 * m_fac * hashDet(b.id * 31 + 5);
            b.wz = 1.6 * m_fac * hashDet(b.id * 37 + 7);
          }
        } else if (!b.grounded) {
          const double min_h = std::max(0.4, std::min({b.hx, b.hy, b.hz}));
          const double fy = surf_y + min_h;
          const double wz_wind = (b.flat_sheet && pr < 0.95) ? (side * 28.0) : 0.0;
          stepRiftNewtonianBody(b.x, b.y, b.z, b.vx, b.vy, b.vz, b.rx, b.ry, b.rz,
                                b.wx, b.wy, b.wz, b.mass_kg, b.area_m2, b.cd,
                                wz_wind, fy, 0.14, 0.76, dt, b.grounded);
        } else {
          const double min_h = std::max(0.4, std::min({b.hx, b.hy, b.hz}));
          const double fy = surf_y + min_h;
          if (b.y > fy + 1.2) b.grounded = false;
          else b.y = fy;
        }
      }
    }

    // Ongoing pipeline fire plume at ruptured crossing!
    if (sub == 0 && pipeline_ruptured_ && blast_age_s_ < 8.5 && (dust_tick_ % 2 == 0)) {
      spawnParticle(-140.0, sampleTerrainY(-140.0, riftCenterZ(-140.0)) + 2.0, riftCenterZ(-140.0),
                    0.0, 22.0, 0.0, 15.0, 2.8, 1.0, 2, 2, dust_tick_ + 6200);
    }

    // 4. Step 20 DriveSim High+ GLB Trees (seismic ground roll + lateral ejecta blast!)
    for (auto& tr : trees_) {
      const double pr = riftProgressAtX(tr.x);
      const double adz = std::abs(tr.z - riftCenterZ(tr.x));
      const double u_lat = (pr > 0.05 && pr < 0.95 && adz < 140.0)
                               ? clampV(72.0 * (1.0 - adz / 150.0) * (1.0 - 0.5 * pr), 0.0, 75.0)
                               : 0.0;
      tr.cur_wind_ms = u_lat;
      tr.flutter_amp += (clampV(u_lat / 45.0, 0.0, 1.4) - tr.flutter_amp) * clampV(dt * 8.0, 0.0, 1.0);
      if (u_lat > 20.0 && tr.leaf_keep > 0.18) {
        tr.leaf_keep = std::max(0.18, tr.leaf_keep - 0.45 * dt);
      }
      if (tr.failure != TreeFailureState::SnappedMidTrunk) {
        const double target_bend = clampV(u_lat / 72.0, 0.0, 0.85);
        tr.bend_rad += (target_bend - tr.bend_rad) * clampV(dt * 4.5, 0.0, 1.0);
        tr.crown_whip_rad = tr.bend_rad * 0.55;
        if (tr.bend_rad > 0.14) tr.failure = TreeFailureState::WhippedPlasticLean;
        if (tr.species != TreeSpeciesKind::Shrub && u_lat > 46.0 && tr.bend_rad > 0.42) {
          tr.failure = TreeFailureState::SnappedMidTrunk;
          tr.upper_x = tr.x;
          tr.upper_y = sampleTerrainY(tr.x, tr.z);
          tr.upper_z = tr.z + tr.blast_dir_z * 1.2;
          tr.upper_vx = 0.0; tr.upper_vy = 1.0; tr.upper_vz = tr.blast_dir_z * 8.0;
          tr.upper_rz = 0.4; tr.upper_wz = 1.6;
        }
      } else if (!tr.upper_grounded) {
        tr.upper_vy -= kGravity * dt;
        tr.upper_y += tr.upper_vy * dt;
        tr.upper_z += tr.upper_vz * dt;
        tr.upper_rz += tr.upper_wz * dt;
        const double fy = sampleTerrainY(tr.upper_x, tr.upper_z) - tr.height_m * tr.snap_height_norm + 0.8;
        if (tr.upper_y <= fy) { tr.upper_y = fy; tr.upper_vy = 0.0; tr.upper_grounded = true; }
      }
    }

    // 5. Step Volumetric Dust Curtain, Incandescent Plume & Pipeline Fire Particles!
    for (std::size_t i = 0; i < particles_.size();) {
      auto& p = particles_[i];
      p.age_s += dt;
      if (p.age_s >= p.max_age_s) {
        particles_.erase(particles_.begin() + static_cast<std::ptrdiff_t>(i));
        continue;
      }
      if (p.kind == 3) {
        p.vy -= kGravity * dt;
        p.vx *= std::exp(-0.9 * dt);
        p.vz *= std::exp(-0.9 * dt);
      } else {
        p.vx *= std::exp(-0.45 * dt);
        p.vz *= std::exp(-0.45 * dt);
        const double buoy = (p.kind == 1 || p.kind == 2) ? 6.5 : (1.2 * std::exp(-p.age_s * 0.6) - 0.5);
        p.vy = (p.vy + buoy * dt) * std::exp(-0.65 * dt);
        p.scale += 3.2 * dt;
        p.heat = std::max(0.0, p.heat - 0.42 * dt);
      }
      p.x += p.vx * dt;
      p.y = std::max(sampleTerrainY(p.x, p.z) + 1.0, p.y + p.vy * dt);
      p.z += p.vz * dt;
      ++i;
    }
  }

  if (detonated_) updateTerrainGrid();

  // 6. Aggregate Kilometer-Scale Rift Telemetry!
  int active_cols = 0;
  double max_prog = 0.0;
  for (int ix = 0; ix < kNx; ++ix) {
    if (x_prog_[static_cast<std::size_t>(ix)] > 0.20) ++active_cols;
    max_prog = std::max(max_prog, x_prog_[static_cast<std::size_t>(ix)]);
  }
  const double active_len = std::min(cfg_.target_rift_length_m,
                                     static_cast<double>(active_cols) * ((2.0 * kHalfX) / static_cast<double>(kNx - 1)));
  int ch_det = 0;
  for (const auto& c : charges_) if (c.detonated) ++ch_det;
  int b_air = 0, b_land = 0, br_col = 0;
  for (const auto& b : bodies_) {
    if (b.kind == 0 || b.kind == 1) {
      if (b.detached) { if (b.grounded) ++b_land; else ++b_air; }
    } else if (b.kind == 2 || b.kind == 3) {
      if (b.detached) ++br_col;
    }
  }
  int t_snap = 0;
  for (const auto& tr : trees_) if (tr.failure == TreeFailureState::SnappedMidTrunk) ++t_snap;

  // Approximate excavated volume (cross-section area ~ 0.62 * W * D * L)
  const double vol_m3 = 0.62 * (target_width_m_ * max_prog) * (target_depth_m_ * max_prog) * active_len;

  summary_.sim_time_s = sim_time_s_;
  summary_.blast_age_s = blast_age_s_;
  summary_.total_yield_kt = cfg_.total_yield_kt;
  summary_.active_rift_length_m = active_len;
  summary_.target_rift_length_m = cfg_.target_rift_length_m;
  summary_.rift_max_width_m = target_width_m_ * max_prog;
  summary_.rift_max_depth_m = target_depth_m_ * max_prog;
  summary_.lateral_ridge_height_m = target_ridge_m_ * max_prog;
  summary_.fault_scarp_offset_m = target_scarp_m_ * max_prog;
  summary_.excavated_volume_m3 = vol_m3;
  summary_.seismic_mw = analyticalRiftMagnitudeMw(cfg_.total_yield_kt, cfg_.technique);
  summary_.rupture_speed_ms = detonated_ ? phys_rupture_speed_ms_ : 0.0;
  summary_.p_wave_radius_m = p_wave_r_m_;
  summary_.charges_detonated = ch_det;
  summary_.charges_total = static_cast<int>(charges_.size());
  summary_.boulders_airborne = b_air;
  summary_.boulders_landed = b_land;
  summary_.boulders_total = 180;
  summary_.bridge_spans_collapsed = br_col;
  summary_.bridge_spans_total = 18;
  summary_.pipeline_ruptured = pipeline_ruptured_;
  summary_.trees_snapped = t_snap;

  switch (cfg_.technique) {
    case RiftBlastTechnique::RowChargeCanal1Km:
      summary_.technique_label = "ROW-CHARGE 1 KM CANAL EXCAVATION (BUGGY / TAIGA)"; break;
    case RiftBlastTechnique::TectonicFaultTrigger:
      summary_.technique_label = "TECTONIC FAULT UNZIPPING + VERTICAL SCARP"; break;
    case RiftBlastTechnique::DirectionalShapedWedge:
      summary_.technique_label = "DIRECTIONAL LINEAR SHAPED-CHARGE V-GORGE"; break;
    case RiftBlastTechnique::KarstCavernCollapse:
      summary_.technique_label = "SUBTERRANEAN 1 KM KARST CAVERN CHAIN COLLAPSE"; break;
  }

  if (!detonated_) {
    summary_.blast_phase = 0;
    summary_.status_label = "1-KM RIFT ARRAY ARMED — DETONATE DIRECTIONAL SEQUENCE";
  } else if (active_len < cfg_.target_rift_length_m * 0.88) {
    summary_.blast_phase = 1;
    summary_.status_label = "ZIPPER RUPTURE UNZIPPING 1-KM EARTH RIFT";
  } else if (b_air > 15) {
    summary_.blast_phase = 2;
    summary_.status_label = "TWIN LATERAL ROCK CURTAINS & BRIDGE COLLAPSE";
  } else {
    summary_.blast_phase = 4;
    summary_.status_label = "1-KM EARTH CANYON EXCAVATED — ALL ROCKS SETTLED";
  }

  return summary_;
}

std::string KilometerRift3DSolver::statusJson() const {
  char buf[760];
  std::snprintf(
      buf, sizeof(buf),
      "{\"tech\":\"%s\",\"t\":%.3f,\"ykt\":%.0f,\"len\":%.0f,\"tlen\":%.0f,\"w\":%.1f,\"d\":%.1f,"
      "\"rdg\":%.1f,\"scp\":%.1f,\"volm\":%.2f,\"mw\":%.2f,\"vrup\":%.0f,\"rp\":%.0f,"
      "\"cdet\":%d,\"ctot\":%d,\"bair\":%d,\"bland\":%d,\"btot\":%d,"
      "\"bcol\":%d,\"btotbr\":%d,\"pipe\":%d,\"tsnap\":%d,\"ph\":%d,\"tlbl\":\"%s\",\"st\":\"%s\"}",
      riftBlastTechniqueLabel(cfg_.technique), summary_.blast_age_s, summary_.total_yield_kt,
      summary_.active_rift_length_m, summary_.target_rift_length_m,
      summary_.rift_max_width_m, summary_.rift_max_depth_m,
      summary_.lateral_ridge_height_m, summary_.fault_scarp_offset_m,
      summary_.excavated_volume_m3 / 1.0e6, summary_.seismic_mw, summary_.rupture_speed_ms,
      summary_.p_wave_radius_m, summary_.charges_detonated, summary_.charges_total,
      summary_.boulders_airborne, summary_.boulders_landed, summary_.boulders_total,
      summary_.bridge_spans_collapsed, summary_.bridge_spans_total,
      summary_.pipeline_ruptured ? 1 : 0, summary_.trees_snapped, summary_.blast_phase,
      summary_.technique_label.c_str(), summary_.status_label.c_str());
  return buf;
}

}  // namespace ms

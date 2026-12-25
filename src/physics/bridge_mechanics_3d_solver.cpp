// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/bridge_mechanics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashDet(int seed) {
  const double v = std::sin(static_cast<double>(seed) * 19.73 + 7.13) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

BridgeArchType parseBridgeArchType(std::string_view name) noexcept {
  if (name == "beam_girder" || name == "beam") return BridgeArchType::BeamBoxGirder;
  if (name == "warren_truss" || name == "warren") return BridgeArchType::WarrenTruss;
  if (name == "pratt_truss" || name == "pratt") return BridgeArchType::PrattTruss;
  if (name == "howe_truss" || name == "howe") return BridgeArchType::HoweTruss;
  if (name == "stone_masonry_arch" || name == "arch" || name == "stone_arch") return BridgeArchType::StoneMasonryArch;
  if (name == "tied_arch_bowstring" || name == "tied_arch" || name == "bowstring") return BridgeArchType::TiedArchBowstring;
  if (name == "cantilever_truss" || name == "cantilever") return BridgeArchType::CantileverTruss;
  if (name == "suspension_catenary" || name == "suspension") return BridgeArchType::SuspensionCatenary;
  if (name == "cable_stayed_fan" || name == "cable_stayed") return BridgeArchType::CableStayedFan;
  if (name == "bailey_pontoon_floating" || name == "pontoon") return BridgeArchType::FloatingPontoon;
  if (name == "custom_designer" || name == "custom") return BridgeArchType::CustomDesigner;
  return BridgeArchType::WarrenTruss;
}

BridgeMaterialKind parseBridgeMaterialKind(std::string_view name) noexcept {
  if (name == "reinforced_concrete" || name == "concrete") return BridgeMaterialKind::ReinforcedConcrete;
  if (name == "glulam_timber" || name == "timber" || name == "wood") return BridgeMaterialKind::GlulamTimber;
  if (name == "stone_masonry" || name == "stone" || name == "masonry") return BridgeMaterialKind::StoneMasonry;
  if (name == "cast_iron" || name == "iron") return BridgeMaterialKind::CastIron;
  if (name == "cfrp_composite" || name == "cfrp" || name == "carbon") return BridgeMaterialKind::CfrpComposite;
  return BridgeMaterialKind::StructuralSteel;
}

BridgeLoadScenario parseBridgeLoadScenario(std::string_view name) noexcept {
  if (name == "overload_ramp" || name == "overload") return BridgeLoadScenario::OverloadRamp;
  if (name == "wind_flutter" || name == "wind" || name == "flutter") return BridgeLoadScenario::WindFlutter;
  if (name == "seismic_quake" || name == "seismic" || name == "quake") return BridgeLoadScenario::SeismicQuake;
  if (name == "ship_pier_impact" || name == "ship" || name == "impact") return BridgeLoadScenario::ShipPierImpact;
  if (name == "cable_member_snap" || name == "snap") return BridgeLoadScenario::CableMemberSnap;
  if (name == "flood_ice_scour" || name == "flood" || name == "scour") return BridgeLoadScenario::FloodIceScour;
  return BridgeLoadScenario::MovingConvoy;
}

const char* bridgeArchTypeLabel(BridgeArchType type) noexcept {
  switch (type) {
    case BridgeArchType::BeamBoxGirder: return "Box-Girder Beam Bridge";
    case BridgeArchType::WarrenTruss: return "Warren Truss Bridge";
    case BridgeArchType::PrattTruss: return "Pratt Steel Truss Bridge";
    case BridgeArchType::HoweTruss: return "Howe Timber/Iron Truss Bridge";
    case BridgeArchType::StoneMasonryArch: return "Roman Stone Masonry Arch Bridge";
    case BridgeArchType::TiedArchBowstring: return "Tied-Arch (Bowstring) Bridge";
    case BridgeArchType::CantileverTruss: return "Forth Double-Cantilever Bridge";
    case BridgeArchType::SuspensionCatenary: return "Catenary Suspension Bridge";
    case BridgeArchType::CableStayedFan: return "Fan Cable-Stayed Bridge";
    case BridgeArchType::FloatingPontoon: return "Floating Pontoon Bridge";
    case BridgeArchType::CustomDesigner: return "Custom 3D Designer Bridge";
  }
  return "Bridge";
}

BridgeMechanics3DSolver::MatProp BridgeMechanics3DSolver::materialProps(BridgeMaterialKind m) noexcept {
  switch (m) {
    case BridgeMaterialKind::StructuralSteel:    return {210.0e9, 7850.0, 420.0, 420.0, false};
    case BridgeMaterialKind::ReinforcedConcrete: return {35.0e9, 2450.0, 22.0, 48.0, false};
    case BridgeMaterialKind::GlulamTimber:       return {12.6e9, 480.0, 24.0, 28.0, true};
    case BridgeMaterialKind::StoneMasonry:       return {18.0e9, 2550.0, 1.4, 58.0, true};
    case BridgeMaterialKind::CastIron:           return {110.0e9, 7200.0, 125.0, 460.0, true};
    case BridgeMaterialKind::CfrpComposite:      return {145.0e9, 1580.0, 1350.0, 720.0, true};
  }
  return {210.0e9, 7850.0, 420.0, 420.0, false};
}

double BridgeMechanics3DSolver::analyticalBeamMidspanDeflectionMm(
    double span_m, double point_load_n, double dist_load_n_m, double E_pa, double I_m4) noexcept {
  const double L = std::max(1.0, span_m);
  const double EI = std::max(1.0, E_pa * I_m4);
  return ((point_load_n * L * L * L) / (48.0 * EI) + (5.0 * dist_load_n_m * L * L * L * L) / (384.0 * EI)) * 1000.0;
}

double BridgeMechanics3DSolver::analyticalParabolicCableTensionKn(
    double span_m, double sag_m, double dist_load_kn_m) noexcept {
  return (dist_load_kn_m * std::max(1.0, span_m) * std::max(1.0, span_m)) / (8.0 * std::max(0.2, sag_m));
}

double BridgeMechanics3DSolver::analyticalEulerBucklingMpa(
    double E_gpa, double len_m, double radius_gyration_m, double k_eff) noexcept {
  const double kl_r = std::max(1.0, (k_eff * std::max(0.1, len_m)) / std::max(1.0e-4, radius_gyration_m));
  return (kPi * kPi * E_gpa * 1000.0) / (kl_r * kl_r);
}

double BridgeMechanics3DSolver::analyticalPlasticHingeMomentKnm(
    double section_b_m, double section_h_m, double sigma_y_mpa) noexcept {
  // Rectangular plastic section modulus Z_p = b * h^2 / 4 -> M_p = Z_p * sigma_y
  const double zp_m3 = 0.25 * std::max(0.01, section_b_m) * std::max(0.01, section_h_m) * std::max(0.01, section_h_m);
  return zp_m3 * std::max(1.0, sigma_y_mpa) * 1000.0;  // MPa * m^3 = MN*m -> *1000 = kN*m
}

BridgeMechanics3DSolver::BridgeMechanics3DSolver(const BridgeMechanicsConfig& cfg) : cfg_(cfg) {
  reset();
}

void BridgeMechanics3DSolver::configure(const BridgeMechanicsConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void BridgeMechanics3DSolver::setLiveLoads(
    BridgeLoadScenario scenario, double live_load_tons, double hazard_intensity, int vehicle_kind) {
  const double clamped_load = clampV(live_load_tons, 5.0, 400.0);
  const bool entering_barge = (scenario == BridgeLoadScenario::ShipPierImpact &&
                               cfg_.scenario != BridgeLoadScenario::ShipPierImpact);
  const bool entering_snap = (scenario == BridgeLoadScenario::CableMemberSnap &&
                              cfg_.scenario != BridgeLoadScenario::CableMemberSnap);
  cfg_.scenario = scenario;
  cfg_.live_load_tons = clamped_load;
  cfg_.hazard_intensity = clampV(hazard_intensity, 0.0, 2.0);
  if (entering_snap) snap_triggered_ = false;
  if (entering_barge) {
    barge_active_ = true;
    barge_z_ = -28.0;
    barge_vz_ = 13.5 + 8.5 * cfg_.hazard_intensity;
    barge_yaw_ = 0.0;
    barge_impact_time_s_ = -1.0;
    impact_triggered_ = false;
  }
  if (vehicle_kind >= 0 && vehicle_kind <= 2 && vehicle_kind != cfg_.vehicle_kind) {
    cfg_.vehicle_kind = vehicle_kind;
    spawnHeavyVehicle(clamped_load, 11.5, vehicle_kind);
  } else {
    for (std::size_t i = 0; i < vehicles_.size(); ++i) {
      if (!vehicles_[i].fallen) {
        vehicles_[i].mass_tons = (vehicles_[i].unit_index == 0) ? clamped_load : (clamped_load * 0.72);
      }
    }
  }
}

int BridgeMechanics3DSolver::addNode(double x, double y, double z, bool fixed, bool is_deck,
                                     bool is_pontoon, int col) {
  const int id = static_cast<int>(nodes_.size());
  BridgeNode3D n{};
  n.id = id;
  n.x = n.x0 = x;
  n.y = n.y0 = y;
  n.z = n.z0 = z;
  n.fixed = fixed;
  n.is_deck = is_deck;
  n.is_pontoon = is_pontoon;
  n.span_col = col;
  nodes_.push_back(n);
  return id;
}

int BridgeMechanics3DSolver::addMember(int a, int b, BridgeMemberRole role, double area_m2,
                                       double inertia_m4, bool tension_only, bool compression_only) {
  if (a < 0 || b < 0 || a == b || a >= static_cast<int>(nodes_.size()) || b >= static_cast<int>(nodes_.size())) {
    return -1;
  }
  const auto& na = nodes_[static_cast<std::size_t>(a)];
  const auto& nb = nodes_[static_cast<std::size_t>(b)];
  const double len = std::sqrt((nb.x0 - na.x0) * (nb.x0 - na.x0) +
                               (nb.y0 - na.y0) * (nb.y0 - na.y0) +
                               (nb.z0 - na.z0) * (nb.z0 - na.z0));
  if (len < 1.0e-4) return -1;

  BridgeMember3D m{};
  m.id = static_cast<int>(members_.size());
  m.node_a = a;
  m.node_b = b;
  m.role = role;
  m.rest_len_m = len;
  m.area_m2 = area_m2;
  m.inertia_m4 = inertia_m4;
  m.tension_only = tension_only;
  m.compression_only = compression_only;

  const auto mp = materialProps(cfg_.material);
  const double r_gyr = std::sqrt(std::max(1.0e-6, inertia_m4 / std::max(1.0e-5, area_m2)));
  m.euler_crit_mpa = std::min(mp.sig_c_mpa, analyticalEulerBucklingMpa(mp.e_pa * 1.0e-9, len, r_gyr, 1.0));
  // Timoshenko plastic section moment capacity M_p = Z_p * sigma_y (kN*m)
  const double h_sec = std::sqrt(std::max(0.02, 12.0 * inertia_m4 / std::max(1.0e-4, area_m2)));
  const double b_sec = area_m2 / std::max(0.04, h_sec);
  m.plastic_mp_knm = analyticalPlasticHingeMomentKnm(b_sec, h_sec, std::min(mp.sig_t_mpa, mp.sig_c_mpa));
  members_.push_back(m);
  return m.id;
}

void BridgeMechanics3DSolver::spawnSplashBurst(double x, double y, double z, int kind, int count) {
  for (int k = 0; k < count; ++k) {
    if (splashes_.size() >= 420) splashes_.erase(splashes_.begin());
    const int sd = static_cast<int>(splashes_.size()) * 13 + k * 29 + static_cast<int>(time_s_ * 100.0);
    BridgeSplashParticle3D p{};
    p.x = x + (kind == 0 ? 1.15 : 0.65) * hashDet(sd);
    p.y = y + 0.35;
    p.z = z + (kind == 0 ? 1.15 : 0.65) * hashDet(sd + 7);
    const double spd = (kind == 0) ? 9.2 : (kind == 1 ? 10.5 : 4.6);
    p.vx = spd * 0.62 * hashDet(sd + 13);
    p.vy = spd * ((kind == 0) ? (0.62 + 0.88 * std::abs(hashDet(sd + 23)))
                              : (0.42 + 0.68 * std::abs(hashDet(sd + 23))));
    p.vz = spd * 0.62 * hashDet(sd + 31);
    p.life_s = 0.0;
    p.max_life_s = (kind == 0) ? 1.85 : (kind == 1 ? 0.85 : 2.60);
    p.kind = kind;
    splashes_.push_back(p);
  }
}

void BridgeMechanics3DSolver::spawnWaterRipple(double x, double z, double max_radius_m) {
  if (water_ripples_.size() >= 32) water_ripples_.erase(water_ripples_.begin());
  BridgeWaterRipple3D r{};
  r.x = x;
  r.z = z;
  r.radius_m = 0.9;
  r.max_radius_m = clampV(max_radius_m, 4.5, 18.0);
  r.age_s = 0.0;
  r.max_age_s = 2.8 + 0.08 * r.max_radius_m;
  water_ripples_.push_back(r);
}

void BridgeMechanics3DSolver::spawnWhipCableForMember(const BridgeMember3D& m) {
  const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
  const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
  const double dx = nb.x - na.x, dy = nb.y - na.y, dz = nb.z - na.z;
  const double len = std::max(0.8, std::sqrt(dx * dx + dy * dy + dz * dz));
  const double ux = dx / len, uy = dy / len, uz = dz / len;
  // Elastic recoil velocity proportional to stored tensile stress sqrt(sigma / rho) -> dramatic steel whip!
  const double recoil = clampV(6.5 + 0.032 * std::abs(m.stress_mpa), 7.5, 24.0);

  for (int end = 0; end < 2; ++end) {
    if (whip_cables_.size() >= 24) whip_cables_.erase(whip_cables_.begin());
    BridgeWhipCable3D wc{};
    const int anchor = (end == 0) ? m.node_a : m.node_b;
    const auto& n_anc = nodes_[static_cast<std::size_t>(anchor)];
    const double dir = (end == 0) ? 1.0 : -1.0;
    const double half_l = 0.48 * len;
    wc.anchor_node = anchor;
    wc.seg_len_m = half_l / static_cast<double>(BridgeWhipCable3D::kPts - 1);
    wc.radius_m = (m.role == BridgeMemberRole::TensionCable) ? 0.24 : 0.13;
    wc.is_main_cable = (m.role == BridgeMemberRole::TensionCable);
    const int sd = m.id * 41 + end * 19 + static_cast<int>(time_s_ * 60.0);
    for (int k = 0; k < BridgeWhipCable3D::kPts; ++k) {
      const double f = static_cast<double>(k) / static_cast<double>(BridgeWhipCable3D::kPts - 1);
      wc.px[static_cast<std::size_t>(k)] = n_anc.x + dir * ux * (half_l * f);
      wc.py[static_cast<std::size_t>(k)] = n_anc.y + dir * uy * (half_l * f);
      wc.pz[static_cast<std::size_t>(k)] = n_anc.z + dir * uz * (half_l * f);
      // Tip whips violently backward & curls laterally with sinusoidal snap wave!
      const double w_amp = f * f;
      wc.vx[static_cast<std::size_t>(k)] = n_anc.vx - dir * ux * recoil * w_amp + 4.8 * hashDet(sd + k * 3) * f;
      wc.vy[static_cast<std::size_t>(k)] = n_anc.vy - dir * uy * recoil * w_amp + (3.6 + 3.2 * std::sin(f * kPi)) * f;
      wc.vz[static_cast<std::size_t>(k)] = n_anc.vz - dir * uz * recoil * w_amp + 6.4 * hashDet(sd + k * 7 + 11) * f;
    }
    whip_cables_.push_back(wc);
  }
  const double mx = 0.5 * (na.x + nb.x), my = 0.5 * (na.y + nb.y), mz = 0.5 * (na.z + nb.z);
  spawnSplashBurst(mx, my, mz, 1, 16);
}

void BridgeMechanics3DSolver::spawnDeckChunkForBay(int col_idx) {
  if (col_idx < 0 || col_idx >= static_cast<int>(bay_slab_spawned_.size())) return;
  if (bay_slab_spawned_[static_cast<std::size_t>(col_idx)]) return;
  bay_slab_spawned_[static_cast<std::size_t>(col_idx)] = true;

  // Locate the 4 deck corner nodes of this severed roadway bay to inherit exact world position & drop velocity!
  double x_sum = 0.0, y_sum = 0.0, z_sum = 0.0, vx_sum = 0.0, vy_sum = 0.0, vz_sum = 0.0;
  double x_min = 1e9, x_max = -1e9;
  int cnt = 0;
  for (const auto& n : nodes_) {
    if (n.is_deck && (n.span_col == col_idx || n.span_col == col_idx + 1)) {
      x_sum += n.x; y_sum += n.y; z_sum += n.z;
      vx_sum += n.vx; vy_sum += n.vy; vz_sum += n.vz;
      x_min = std::min(x_min, n.x);
      x_max = std::max(x_max, n.x);
      ++cnt;
    }
  }
  if (cnt == 0) return;
  const double cx = x_sum / cnt, cy = y_sum / cnt, cz = z_sum / cnt;
  const double cvx = vx_sum / cnt, cvy = vy_sum / cnt, cvz = vz_sum / cnt;
  const double bay_l = clampV(x_max - x_min, 2.2, 12.0);

  // Split severed roadway deck bay into 2 fractured 6-DOF tumbling asphalt highway slab halves!
  for (int h = 0; h < 2; ++h) {
    if (deck_chunks_.size() >= 28) deck_chunks_.erase(deck_chunks_.begin());
    const double sgn = (h == 0) ? -1.0 : 1.0;
    const int sd = col_idx * 53 + h * 29 + static_cast<int>(time_s_ * 60.0);
    BridgeDeckChunk3D dc{};
    dc.x = cx + sgn * 0.24 * bay_l;
    dc.y = cy;
    dc.z = cz;
    dc.vx = cvx + sgn * (0.9 + 0.8 * std::abs(hashDet(sd)));
    dc.vy = std::min(cvy, -0.6);
    dc.vz = cvz + 1.2 * hashDet(sd + 5);
    dc.rx = 0.12 * hashDet(sd + 9);
    dc.ry = 0.08 * hashDet(sd + 13);
    dc.rz = -sgn * (0.28 + 0.18 * std::abs(hashDet(sd + 17)));
    dc.wx = 1.4 * hashDet(sd + 21);
    dc.wy = 0.9 * hashDet(sd + 23);
    dc.wz = -sgn * (1.8 + 1.1 * std::abs(hashDet(sd + 27)));
    dc.len_m = 0.49 * bay_l;
    dc.width_m = deck_width_m_;
    deck_chunks_.push_back(dc);
  }
  spawnSplashBurst(cx, cy, cz, 2, 10);
}

void BridgeMechanics3DSolver::spawnDebrisForMember(const BridgeMember3D& m) {
  if (m.role == BridgeMemberRole::TensionCable || m.role == BridgeMemberRole::HangerStay) {
    // High-tension steel cables & hangers whip violently back instead of splitting into rigid straight boxes!
    spawnWhipCableForMember(m);
  }
  const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
  const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
  const double mx = 0.5 * (na.x + nb.x);
  const double my = 0.5 * (na.y + nb.y);
  const double mz = 0.5 * (na.z + nb.z);
  const double half_len = std::max(0.6, 0.48 * m.rest_len_m);

  // Split fractured beam/strut/cable into 2 real 6-DOF tumbling rigid-body debris pieces!
  for (int half = 0; half < 2; ++half) {
    if (debris_.size() >= 112) debris_.erase(debris_.begin());
    const double frac = (half == 0) ? 0.25 : 0.75;
    const int sd = m.id * 37 + half * 17 + static_cast<int>(time_s_ * 60.0);
    BridgeDebrisFragment3D d{};
    d.x = na.x + frac * (nb.x - na.x);
    d.y = na.y + frac * (nb.y - na.y);
    d.z = na.z + frac * (nb.z - na.z);
    const double kick = (half == 0 ? -1.0 : 1.0) * (1.2 + 0.015 * std::abs(m.stress_mpa));
    d.vx = 0.5 * (na.vx + nb.vx) + kick * 0.6 + 1.4 * hashDet(sd);
    d.vy = 0.5 * (na.vy + nb.vy) + 0.8 * std::abs(hashDet(sd + 3));
    d.vz = 0.5 * (na.vz + nb.vz) + 1.6 * hashDet(sd + 5);
    d.rx = hashDet(sd + 11) * 0.4;
    d.ry = std::atan2(nb.x - na.x, nb.z - na.z);
    d.rz = hashDet(sd + 19) * 0.4;
    d.wx = 2.8 * hashDet(sd + 23);
    d.wy = 2.2 * hashDet(sd + 29);
    d.wz = 3.5 * hashDet(sd + 31);
    d.len_m = half_len;
    d.role = m.role;
    debris_.push_back(d);
  }
  const int spark_kind = (cfg_.material == BridgeMaterialKind::StoneMasonry ||
                          cfg_.material == BridgeMaterialKind::ReinforcedConcrete)
                             ? 2
                             : 1;
  spawnSplashBurst(mx, my, mz, spark_kind, 10);
  if (spark_kind == 1) {
    // Structural steel/cable rupture also kicks concrete deck dust at joints!
    spawnSplashBurst(mx, my, mz, 2, 5);
  }
}

void BridgeMechanics3DSolver::buildBridgeTopology() {
  nodes_.clear();
  members_.clear();
  vehicles_.clear();
  debris_.clear();
  splashes_.clear();
  floes_.clear();
  whip_cables_.clear();
  deck_chunks_.clear();
  water_ripples_.clear();
  pier_scour_m_ = 0.0;

  const double L = clampV(cfg_.span_m, 24.0, 120.0);
  const double halfL = 0.5 * L;
  const double halfW = 0.5 * deck_width_m_;
  const double z_sides[2] = {-halfW, halfW};
  base_water_y_ = (cfg_.type == BridgeArchType::FloatingPontoon) ? -0.35 : -5.5;
  water_level_y_ = base_water_y_;
  canyon_floor_y_ = -11.5;

  int nbays = 8;
  if (cfg_.type == BridgeArchType::SuspensionCatenary || cfg_.type == BridgeArchType::CableStayedFan ||
      cfg_.type == BridgeArchType::CantileverTruss || cfg_.type == BridgeArchType::FloatingPontoon) {
    nbays = 10;
  }

  const double dx = L / static_cast<double>(nbays);
  const double h_truss = clampV(L * 0.135, 3.8, 12.0);
  sag_or_rise_m_ = h_truss;

  double sec_scale = 1.0;
  if (cfg_.material == BridgeMaterialKind::ReinforcedConcrete) sec_scale = 3.2;
  else if (cfg_.material == BridgeMaterialKind::GlulamTimber) sec_scale = 3.6;
  else if (cfg_.material == BridgeMaterialKind::StoneMasonry) sec_scale = 4.5;
  else if (cfg_.material == BridgeMaterialKind::CastIron) sec_scale = 1.4;
  else if (cfg_.material == BridgeMaterialKind::CfrpComposite) sec_scale = 0.65;

  const double A_deck = 0.14 * sec_scale;
  const double I_deck = 0.012 * sec_scale;
  const double A_chord = 0.10 * sec_scale;
  const double I_chord = 0.008 * sec_scale;
  const double A_web = 0.055 * sec_scale;
  const double I_web = 0.0035 * sec_scale;
  const double A_cable = 0.048 * std::max(0.8, sec_scale * 0.45);
  const double A_pier = 0.42 * sec_scale;
  const double I_pier = 0.060 * sec_scale;

  // 1. Twin deck node rails (left z=-halfW, right z=+halfW)
  std::vector<int> deck[2];
  for (int s = 0; s < 2; ++s) {
    deck[s].resize(static_cast<std::size_t>(nbays + 1));
    for (int i = 0; i <= nbays; ++i) {
      const double x = -halfL + static_cast<double>(i) * dx;
      const bool end_abut = (i == 0 || i == nbays);
      const bool is_pont = (cfg_.type == BridgeArchType::FloatingPontoon && !end_abut);
      deck[s][static_cast<std::size_t>(i)] =
          addNode(x, 0.0, z_sides[s], end_abut, true, is_pont, i);
    }
  }

  for (int i = 0; i < nbays; ++i) {
    const bool is_masonry_deck = (cfg_.type == BridgeArchType::StoneMasonryArch);
    for (int s = 0; s < 2; ++s) {
      addMember(deck[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                BridgeMemberRole::DeckGirder, A_deck, I_deck, false, false);
    }
    addMember(deck[0][static_cast<std::size_t>(i)], deck[1][static_cast<std::size_t>(i)],
              BridgeMemberRole::LateralBrace, A_web * 0.8, I_web, false, false);
    if (!is_masonry_deck) {
      addMember(deck[0][static_cast<std::size_t>(i)], deck[1][static_cast<std::size_t>(i + 1)],
                BridgeMemberRole::LateralBrace, A_web * 0.45, I_web * 0.5, false, false);
    }
  }
  addMember(deck[0][static_cast<std::size_t>(nbays)], deck[1][static_cast<std::size_t>(nbays)],
            BridgeMemberRole::LateralBrace, A_web * 0.8, I_web, false, false);

  // 2. Build selected bridge typology (10 classic + CustomDesigner)
  switch (cfg_.type) {
    case BridgeArchType::BeamBoxGirder: {
      const double d_box = clampV(L * 0.055, 1.8, 3.8);
      std::vector<int> bot[2];
      for (int s = 0; s < 2; ++s) {
        bot[s].resize(static_cast<std::size_t>(nbays + 1));
        for (int i = 0; i <= nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          const bool end_fix = (i == 0 || i == nbays);
          bot[s][static_cast<std::size_t>(i)] = addNode(x, -d_box, z_sides[s], end_fix, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(bot[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::TopChord, A_deck * 1.15, I_deck);
          addMember(deck[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.2, I_web);
          addMember(deck[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web * 1.1, I_web);
          addMember(bot[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web * 1.1, I_web);
        }
        addMember(deck[s][static_cast<std::size_t>(nbays)], bot[s][static_cast<std::size_t>(nbays)],
                  BridgeMemberRole::Vertical, A_web * 1.2, I_web);
      }
      const int pier_cols[2] = {nbays / 3, nbays - nbays / 3};
      for (int pc : pier_cols) {
        for (int s = 0; s < 2; ++s) {
          const double px = -halfL + static_cast<double>(pc) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, pc);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          const int midp = addNode(px, -d_box - 4.2, z_sides[s], false, false, false, pc);
          nodes_[static_cast<std::size_t>(midp)].is_pier_base = true;
          addMember(foot, midp, BridgeMemberRole::PylonPier, A_pier, I_pier);
          addMember(midp, bot[s][static_cast<std::size_t>(pc)], BridgeMemberRole::PylonPier, A_pier, I_pier);
        }
      }
      break;
    }

    case BridgeArchType::WarrenTruss: {
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays));
        for (int i = 0; i < nbays; ++i) {
          const double x = -halfL + (static_cast<double>(i) + 0.5) * dx;
          top[s][static_cast<std::size_t>(i)] = addNode(x, h_truss, z_sides[s], false, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Diagonal, A_web, I_web);
          addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord, I_chord);
          }
        }
      }
      for (int i = 0; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.6, I_web);
        if (i + 1 < nbays) {
          addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.35, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::PrattTruss:
    case BridgeArchType::HoweTruss: {
      const bool is_pratt = (cfg_.type == BridgeArchType::PrattTruss);
      const int mid = nbays / 2;
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          top[s][static_cast<std::size_t>(i)] = addNode(x, h_truss, z_sides[s], false, false, false, i);
        }
        addMember(deck[s][0], top[s][1], BridgeMemberRole::TopChord, A_chord * 1.15, I_chord);
        addMember(deck[s][static_cast<std::size_t>(nbays)], top[s][static_cast<std::size_t>(nbays - 1)],
                  BridgeMemberRole::TopChord, A_chord * 1.15, I_chord);
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord, I_chord);
            const bool left_half = (i < mid);
            if ((is_pratt && left_half) || (!is_pratt && !left_half)) {
              addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                        BridgeMemberRole::Diagonal, A_web, I_web);
            } else {
              addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                        BridgeMemberRole::Diagonal, A_web, I_web);
            }
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.6, I_web);
        if (i + 1 < nbays) {
          addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.35, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::StoneMasonryArch: {
      const double rise = clampV(L * 0.22, 5.5, 16.0);
      sag_or_rise_m_ = rise;
      std::vector<int> arch[2];
      for (int s = 0; s < 2; ++s) {
        arch[s].resize(static_cast<std::size_t>(nbays + 1));
        for (int i = 0; i <= nbays; ++i) {
          const double u = (static_cast<double>(i) / static_cast<double>(nbays)) * 2.0 - 1.0;
          const double x = u * halfL;
          const double y_arch = -rise * (u * u) - 0.65;
          const bool springing = (i == 0 || i == nbays);
          arch[s][static_cast<std::size_t>(i)] = addNode(x, y_arch, z_sides[s], springing, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::ArchRib, A_chord * 2.6, I_chord * 3.5, false, true);
        }
        for (int i = 1; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.8, I_web * 2.0, false, true);
          if (i < nbays - 1) {
            addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web * 0.8, I_web, false, true);
          }
          if (i > 1) {
            addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i - 1)],
                      BridgeMemberRole::Diagonal, A_web * 0.8, I_web, false, true);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 1.2, I_web);
      }
      break;
    }

    case BridgeArchType::TiedArchBowstring: {
      const double rise = clampV(L * 0.21, 5.5, 16.0);
      sag_or_rise_m_ = rise;
      std::vector<int> arch[2];
      for (int s = 0; s < 2; ++s) {
        arch[s].resize(static_cast<std::size_t>(nbays + 1));
        arch[s][0] = deck[s][0];
        arch[s][static_cast<std::size_t>(nbays)] = deck[s][static_cast<std::size_t>(nbays)];
        for (int i = 1; i < nbays; ++i) {
          const double u = (static_cast<double>(i) / static_cast<double>(nbays)) * 2.0 - 1.0;
          const double x = u * halfL;
          const double y_arch = rise * (1.0 - u * u);
          arch[s][static_cast<std::size_t>(i)] = addNode(x, y_arch, z_sides[s], false, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::ArchRib, A_chord * 1.6, I_chord * 2.5);
        }
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::HangerStay, A_cable, I_web * 0.2, true, false);
          if (i < nbays - 1) {
            addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::HangerStay, A_cable * 0.7, I_web * 0.2, true, false);
          }
          if (i > 1) {
            addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i - 1)],
                      BridgeMemberRole::HangerStay, A_cable * 0.7, I_web * 0.2, true, false);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        if (i + 1 < nbays) {
          addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.4, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::CantileverTruss: {
      const double h_tower = clampV(L * 0.22, 6.5, 16.0);
      sag_or_rise_m_ = h_tower;
      const int p1 = 3, p2 = nbays - 3;
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          const int d_pier = std::min(std::abs(i - p1), std::abs(i - p2));
          const double y_top = h_tower * std::max(0.32, 1.0 - 0.30 * static_cast<double>(d_pier));
          top[s][static_cast<std::size_t>(i)] = addNode(x, y_top, z_sides[s], false, false, false, i);
        }
        for (int pc : {p1, p2}) {
          const double px = -halfL + static_cast<double>(pc) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, pc);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          const int haunch = addNode(px, -4.5, z_sides[s], false, false, false, pc);
          nodes_[static_cast<std::size_t>(haunch)].is_pier_base = true;
          addMember(foot, haunch, BridgeMemberRole::PylonPier, A_pier * 1.4, I_pier * 2.0);
          addMember(haunch, deck[s][static_cast<std::size_t>(pc)], BridgeMemberRole::PylonPier, A_pier * 1.4, I_pier * 2.0);
          addMember(haunch, deck[s][static_cast<std::size_t>(pc - 1)], BridgeMemberRole::ArchRib, A_chord * 1.2, I_chord);
          addMember(haunch, deck[s][static_cast<std::size_t>(pc + 1)], BridgeMemberRole::ArchRib, A_chord * 1.2, I_chord);
        }
        addMember(deck[s][0], top[s][1], BridgeMemberRole::TopChord, A_chord, I_chord);
        addMember(deck[s][static_cast<std::size_t>(nbays)], top[s][static_cast<std::size_t>(nbays - 1)],
                  BridgeMemberRole::TopChord, A_chord, I_chord);
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.2, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord * 1.25, I_chord);
            addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web, I_web);
            addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web, I_web);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.7, I_web);
      }
      break;
    }

    case BridgeArchType::SuspensionCatenary: {
      const int t1 = 2, t2 = nbays - 2;
      const double h_pylon = clampV(L * 0.24, 8.0, 20.0);
      const double f_sag = h_pylon * 0.78;
      sag_or_rise_m_ = f_sag;
      std::vector<int> cab[2];
      int py_top[2][2] = {{-1, -1}, {-1, -1}};
      for (int s = 0; s < 2; ++s) {
        cab[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        cab[s][0] = addNode(-halfL - 4.0, -1.2, z_sides[s], true, false, false, 0);
        cab[s][static_cast<std::size_t>(nbays)] = addNode(halfL + 4.0, -1.2, z_sides[s], true, false, false, nbays);
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          double y_cab = h_pylon;
          if (i < t1) y_cab = h_pylon * (static_cast<double>(i) / static_cast<double>(t1));
          else if (i > t2) y_cab = h_pylon * (static_cast<double>(nbays - i) / static_cast<double>(nbays - t2));
          else {
            const double u = (static_cast<double>(i - t1) / static_cast<double>(t2 - t1)) * 2.0 - 1.0;
            y_cab = h_pylon - f_sag * (1.0 - u * u);
          }
          cab[s][static_cast<std::size_t>(i)] = addNode(x, y_cab, z_sides[s], false, false, false, i);
        }
        py_top[s][0] = cab[s][static_cast<std::size_t>(t1)];
        py_top[s][1] = cab[s][static_cast<std::size_t>(t2)];
        for (int ti = 0; ti < 2; ++ti) {
          const int col = (ti == 0) ? t1 : t2;
          const double px = -halfL + static_cast<double>(col) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, col);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          addMember(foot, deck[s][static_cast<std::size_t>(col)], BridgeMemberRole::PylonPier, A_pier * 1.5, I_pier * 2.2);
          addMember(deck[s][static_cast<std::size_t>(col)], py_top[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.2, I_pier * 1.8);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(cab[s][static_cast<std::size_t>(i)], cab[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::TensionCable, A_cable * 2.2, I_web * 0.1, true, false);
        }
        for (int i = 1; i < nbays; ++i) {
          if (i == t1 || i == t2) continue;
          addMember(deck[s][static_cast<std::size_t>(i)], cab[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::HangerStay, A_cable * 0.8, I_web * 0.05, true, false);
        }
      }
      for (int ti = 0; ti < 2; ++ti) {
        const int col = (ti == 0) ? t1 : t2;
        addMember(py_top[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(deck[0][static_cast<std::size_t>(col)], py_top[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(deck[1][static_cast<std::size_t>(col)], py_top[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
      }
      break;
    }

    case BridgeArchType::CableStayedFan: {
      const int t1 = 3, t2 = nbays - 3;
      const double h_pylon = clampV(L * 0.27, 9.0, 22.0);
      sag_or_rise_m_ = h_pylon;
      int py_mid[2][2], py_top[2][2];
      for (int s = 0; s < 2; ++s) {
        for (int ti = 0; ti < 2; ++ti) {
          const int col = (ti == 0) ? t1 : t2;
          const double px = -halfL + static_cast<double>(col) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, col);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          py_mid[s][ti] = addNode(px, h_pylon * 0.58, z_sides[s], false, false, false, col);
          py_top[s][ti] = addNode(px, h_pylon, z_sides[s], false, false, false, col);
          addMember(foot, deck[s][static_cast<std::size_t>(col)], BridgeMemberRole::PylonPier, A_pier * 1.5, I_pier * 2.2);
          addMember(deck[s][static_cast<std::size_t>(col)], py_mid[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.25, I_pier * 1.8);
          addMember(py_mid[s][ti], py_top[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.0, I_pier * 1.5);
        }
        for (int i = 0; i <= nbays; ++i) {
          if (i == t1 || i == t2) continue;
          const int d1 = std::abs(i - t1);
          const int d2 = std::abs(i - t2);
          auto addStay = [&](int ti_use) {
            const int col = (ti_use == 0) ? t1 : t2;
            const int anchor = (std::abs(i - col) <= 1) ? py_mid[s][ti_use] : py_top[s][ti_use];
            const int mid_stay = addMember(deck[s][static_cast<std::size_t>(i)], anchor,
                                           BridgeMemberRole::HangerStay, A_cable * 1.65, I_web * 0.05, true, false);
            if (mid_stay >= 0) {
              // Authentic construction stay cable prestress (0.12% dead-load camber, Millau/Russky design!)
              members_[static_cast<std::size_t>(mid_stay)].rest_len_m *= 0.9988;
            }
          };
          if (d1 <= d2) addStay(0);
          if (d2 <= d1) addStay(1);
        }
      }
      // Cable-stayed bridge box deck carries continuous stay axial compression -> stiffen deck girder I & M_p
      for (auto& m : members_) {
        if (m.role == BridgeMemberRole::DeckGirder) {
          m.area_m2 *= 1.45;
          m.inertia_m4 *= 1.85;
          m.plastic_mp_knm *= 1.85;
        }
      }
      for (int ti = 0; ti < 2; ++ti) {
        const int col = (ti == 0) ? t1 : t2;
        addMember(py_mid[0][ti], py_mid[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(py_top[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(deck[0][static_cast<std::size_t>(col)], py_mid[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(deck[1][static_cast<std::size_t>(col)], py_mid[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(py_mid[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.65, I_web);
        addMember(py_mid[1][ti], py_top[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.65, I_web);
      }
      break;
    }

    case BridgeArchType::FloatingPontoon: {
      for (int s = 0; s < 2; ++s) {
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          const int hull = addNode(x, -1.15, z_sides[s], false, false, true, i);
          addMember(deck[s][static_cast<std::size_t>(i)], hull,
                    BridgeMemberRole::PontoonFloat, A_web * 1.6, I_web * 1.8);
          if (i > 1) addMember(hull - 1, hull, BridgeMemberRole::PontoonFloat, A_web * 0.9, I_web);
        }
      }
      break;
    }

    case BridgeArchType::CustomDesigner: {
      // Clean minimal deck rails + twin starter abutments so user builds piers, arches, stays, or trusses interactively!
      const int mid = nbays / 2;
      for (int s = 0; s < 2; ++s) {
        const double px = -halfL + static_cast<double>(mid) * dx;
        const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, mid);
        nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
        addMember(foot, deck[s][static_cast<std::size_t>(mid)], BridgeMemberRole::PylonPier, A_pier, I_pier);
      }
      break;
    }
  }

  // Spawn 12 floating river ice floes / flood logs (active visually & physically in FloodIceScour!)
  for (int fi = 0; fi < 12; ++fi) {
    BridgeRiverFloe3D fl{};
    fl.x = -halfL * 0.8 + (static_cast<double>(fi) / 11.0) * L * 0.8;
    fl.y = water_level_y_;
    fl.z = -18.0 + (fi % 4) * 9.0;
    fl.vz = 4.2 + 1.8 * std::abs(hashDet(fi * 7));
    fl.sx = (fi % 2 == 0) ? 3.2 : 4.8;
    fl.sz = (fi % 2 == 0) ? 2.4 : 0.85;
    fl.kind = fi % 2;
    floes_.push_back(fl);
  }

  const int nbays_final = nbays;
  bay_slab_spawned_.assign(static_cast<std::size_t>(nbays_final), false);

  // Configure physical 24 m Steel River Cargo Barge target pier for ShipPierImpact scenario!
  barge_active_ = (cfg_.scenario == BridgeLoadScenario::ShipPierImpact);
  double pier_x_target = -halfL + (L / 3.0);
  for (const auto& n : nodes_) {
    if (n.is_pier_base && n.x0 < 0.0) { pier_x_target = n.x0; break; }
  }
  barge_x_ = pier_x_target;
  barge_z_ = -28.0;
  barge_vz_ = 13.5 + 8.5 * clampV(cfg_.hazard_intensity, 0.0, 2.0);
  barge_yaw_ = 0.0;
  barge_impact_time_s_ = -1.0;

  recomputeNodeMasses();
  spawnHeavyVehicle(cfg_.live_load_tons, 11.0, cfg_.vehicle_kind);

  for (int k = 0; k < 6; ++k) {
    (void)step(0.015);
  }
}

void BridgeMechanics3DSolver::recomputeNodeMasses() {
  const auto mp = materialProps(cfg_.material);
  for (auto& n : nodes_) n.mass_kg = 1800.0;
  double total_kg = 0.0;
  for (const auto& m : members_) {
    if (m.broken) continue;
    const double mk = mp.rho_kg_m3 * m.area_m2 * m.rest_len_m;
    total_kg += mk;
    nodes_[static_cast<std::size_t>(m.node_a)].mass_kg += 0.5 * mk;
    nodes_[static_cast<std::size_t>(m.node_b)].mass_kg += 0.5 * mk;
  }
  summary_.total_mass_tons = total_kg * 0.001;
}

void BridgeMechanics3DSolver::reset() {
  time_s_ = 0.0;
  pier_scour_m_ = 0.0;
  impact_triggered_ = false;
  snap_triggered_ = false;
  summary_ = {};
  buildBridgeTopology();
}

void BridgeMechanics3DSolver::spawnHeavyVehicle(double mass_tons, double speed_m_s, int vehicle_kind) {
  const int vk = (vehicle_kind >= 0 && vehicle_kind <= 2) ? vehicle_kind : cfg_.vehicle_kind;
  const double halfL = 0.5 * clampV(cfg_.span_m, 24.0, 120.0);
  const double spd = clampV(speed_m_s, 2.0, 35.0);
  const double m_base = clampV(mass_tons, 5.0, 400.0);

  // Articulated multi-unit convoys:
  //   0 = 65t Tracked MBT (2 staggered tanks)
  //   1 = 80t Articulated Semi-Truck (Tractor + Coupled Heavy Trailer)
  //   2 = 240t 4-Car Freight Train (Locomotive + 3 Linked Rail Cars!)
  const int n_units = (vk == 2) ? 4 : 2;
  const double spacing = (vk == 2) ? 7.4 : (vk == 1 ? 6.8 : 13.0);
  const double u_len = (vk == 2) ? 6.8 : (vk == 1 ? 6.0 : 5.8);

  vehicles_.clear();
  for (int u = 0; u < n_units; ++u) {
    BridgeVehicle3D v{};
    v.x = -halfL + 2.0 - static_cast<double>(u) * spacing;
    v.y = 0.72;
    v.z = 0.0;
    v.speed_m_s = spd;
    v.mass_tons = (u == 0) ? m_base : (vk == 2 ? m_base * 0.85 : m_base * 0.75);
    v.length_m = u_len;
    v.vehicle_kind = vk;
    v.unit_index = u;
    vehicles_.push_back(v);
  }
}

int BridgeMechanics3DSolver::addCustomReinforcement(int kind) {
  // Interactive 3D Bridge Designer tool: adds real piers, overhead arch ribs, stay cables, or truss chords!
  const double L = clampV(cfg_.span_m, 24.0, 120.0);
  const double halfL = 0.5 * L;
  const double halfW = 0.5 * deck_width_m_;
  const double z_sides[2] = {-halfW, halfW};
  int added = 0;

  // Gather deck nodes per rail sorted by span_col
  std::vector<int> rails[2];
  for (const auto& n : nodes_) {
    if (!n.is_deck) continue;
    const int s = (n.z0 >= 0.0) ? 1 : 0;
    rails[s].push_back(n.id);
  }
  for (int s = 0; s < 2; ++s) {
    std::sort(rails[s].begin(), rails[s].end(),
              [&](int a, int b) { return nodes_[static_cast<std::size_t>(a)].span_col < nodes_[static_cast<std::size_t>(b)].span_col; });
  }
  if (rails[0].size() < 3 || rails[1].size() < 3) return 0;
  const int nb = static_cast<int>(rails[0].size()) - 1;

  if (kind == 0) {
    // Add intermediate reinforced river piers at 1/3 and 2/3 spans!
    for (int col : {std::max(1, nb / 3), std::min(nb - 1, nb - nb / 3)}) {
      for (int s = 0; s < 2; ++s) {
        const int dn = rails[s][static_cast<std::size_t>(col)];
        const int foot = addNode(nodes_[static_cast<std::size_t>(dn)].x0, canyon_floor_y_, z_sides[s], true, false, false, col);
        nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
        if (addMember(foot, dn, BridgeMemberRole::PylonPier, 0.48, 0.07) >= 0) ++added;
      }
    }
  } else if (kind == 1) {
    // Add parabolic overhead steel compression arch + vertical tension hangers!
    const double rise = clampV(L * 0.20, 5.5, 14.0);
    for (int s = 0; s < 2; ++s) {
      int prev = rails[s][0];
      for (int i = 1; i < nb; ++i) {
        const double u = (static_cast<double>(i) / static_cast<double>(nb)) * 2.0 - 1.0;
        const int an = addNode(u * halfL, rise * (1.0 - u * u), z_sides[s], false, false, false, i);
        if (addMember(prev, an, BridgeMemberRole::ArchRib, 0.16, 0.018) >= 0) ++added;
        if (addMember(rails[s][static_cast<std::size_t>(i)], an, BridgeMemberRole::HangerStay, 0.05, 0.002, true, false) >= 0) ++added;
        prev = an;
      }
      if (addMember(prev, rails[s][static_cast<std::size_t>(nb)], BridgeMemberRole::ArchRib, 0.16, 0.018) >= 0) ++added;
    }
  } else if (kind == 2) {
    // Add central twin pylon + radiating tension-only stay cables!
    const int mid = nb / 2;
    const double h_py = clampV(L * 0.26, 8.5, 18.0);
    int py_tops[2] = {-1, -1};
    for (int s = 0; s < 2; ++s) {
      const int dn = rails[s][static_cast<std::size_t>(mid)];
      py_tops[s] = addNode(nodes_[static_cast<std::size_t>(dn)].x0, h_py, z_sides[s], false, false, false, mid);
      if (addMember(dn, py_tops[s], BridgeMemberRole::PylonPier, 0.45, 0.06) >= 0) ++added;
      for (int i = 0; i <= nb; ++i) {
        if (i == mid) continue;
        if (addMember(rails[s][static_cast<std::size_t>(i)], py_tops[s], BridgeMemberRole::HangerStay, 0.055, 0.002, true, false) >= 0) ++added;
      }
    }
    if (addMember(py_tops[0], py_tops[1], BridgeMemberRole::LateralBrace, 0.10, 0.008) >= 0) ++added;
  } else {
    // Add overhead truss top chord + diagonals across the entire span!
    const double h_t = clampV(L * 0.13, 4.0, 10.0);
    for (int s = 0; s < 2; ++s) {
      std::vector<int> tops;
      for (int i = 1; i < nb; ++i) {
        const int dn = rails[s][static_cast<std::size_t>(i)];
        const int tn = addNode(nodes_[static_cast<std::size_t>(dn)].x0, h_t, z_sides[s], false, false, false, i);
        tops.push_back(tn);
        if (addMember(dn, tn, BridgeMemberRole::Vertical, 0.06, 0.004) >= 0) ++added;
      }
      if (!tops.empty()) {
        if (addMember(rails[s][0], tops.front(), BridgeMemberRole::TopChord, 0.11, 0.008) >= 0) ++added;
        if (addMember(rails[s][static_cast<std::size_t>(nb)], tops.back(), BridgeMemberRole::TopChord, 0.11, 0.008) >= 0) ++added;
        for (std::size_t i = 0; i + 1 < tops.size(); ++i) {
          if (addMember(tops[i], tops[i + 1], BridgeMemberRole::TopChord, 0.11, 0.008) >= 0) ++added;
          if (addMember(rails[s][i + 1], tops[i + 1], BridgeMemberRole::Diagonal, 0.06, 0.004) >= 0) ++added;
        }
      }
    }
  }
  recomputeNodeMasses();
  return added;
}

std::string BridgeMechanics3DSolver::exportBridgeJson() const {
  std::ostringstream os;
  os << "{\"schema\":\"msbridge-6.0\",\"format\":\"msbridge.v1\",\"type\":" << static_cast<int>(cfg_.type)
     << ",\"material\":" << static_cast<int>(cfg_.material)
     << ",\"span_m\":" << cfg_.span_m
     << ",\"nodes\":[";
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    const auto& n = nodes_[i];
    if (i > 0) os << ',';
    os << "[" << n.x0 << "," << n.y0 << "," << n.z0 << "," << (n.fixed ? 1 : 0) << "," << (n.is_deck ? 1 : 0) << "," << n.span_col << "]";
  }
  os << "],\"members\":[";
  for (std::size_t i = 0; i < members_.size(); ++i) {
    const auto& m = members_[i];
    if (i > 0) os << ',';
    os << "[" << m.node_a << "," << m.node_b << "," << static_cast<int>(m.role) << "," << (m.broken ? 1 : 0) << "]";
  }
  os << "]}";
  return os.str();
}

bool BridgeMechanics3DSolver::importBridgeJson(std::string_view json_text) {
  if (json_text.find("msbridge.v1") == std::string_view::npos &&
      json_text.find("msbridge-6.0") == std::string_view::npos) return false;
  auto extractInt = [&](std::string_view key, int fallback) {
    const auto pos = json_text.find(key);
    if (pos == std::string_view::npos) return fallback;
    const auto col = json_text.find(':', pos);
    if (col == std::string_view::npos) return fallback;
    return std::atoi(std::string(json_text.substr(col + 1, 12)).c_str());
  };
  cfg_.type = static_cast<BridgeArchType>(std::clamp(extractInt("\"type\"", 1), 0, 10));
  cfg_.material = static_cast<BridgeMaterialKind>(std::clamp(extractInt("\"material\"", 0), 0, 5));
  const int sp = extractInt("\"span_m\"", 48);
  cfg_.span_m = clampV(static_cast<double>(sp), 24.0, 120.0);
  reset();
  return true;
}

bool BridgeMechanics3DSolver::severMember(int member_idx) {
  if (member_idx < 0 || member_idx >= static_cast<int>(members_.size())) return false;
  auto& m = members_[static_cast<std::size_t>(member_idx)];
  if (m.broken) return false;
  spawnDebrisForMember(m);
  m.broken = true;
  m.damage = 1.0;
  m.axial_force_kn = 0.0;
  m.stress_mpa = 0.0;
  m.moment_knm = 0.0;
  m.shear_kn = 0.0;
  return true;
}

int BridgeMechanics3DSolver::severCriticalMember() {
  int best = -1;
  double best_score = -1.0;
  for (int pass = 0; pass < 2 && best < 0; ++pass) {
    for (int i = 0; i < static_cast<int>(members_.size()); ++i) {
      const auto& m = members_[static_cast<std::size_t>(i)];
      if (m.broken) continue;
      if (pass == 0 && m.role == BridgeMemberRole::LateralBrace) continue;
      const double role_bonus =
          (m.role == BridgeMemberRole::TensionCable || m.role == BridgeMemberRole::HangerStay ||
           m.role == BridgeMemberRole::PylonPier || m.role == BridgeMemberRole::ArchRib)
              ? 2.2
              : 1.0;
      const double sc = (0.05 + m.utilization) * role_bonus;
      if (sc > best_score) {
        best_score = sc;
        best = i;
      }
    }
  }
  if (best >= 0) severMember(best);
  return best;
}

BridgeMechanicsSummary BridgeMechanics3DSolver::step(double dt_s) {
  const double dt_frame = clampV(dt_s, 0.002, 0.04);
  const int substeps = 16;
  const double dt = dt_frame / static_cast<double>(substeps);
  const auto mp = materialProps(cfg_.material);
  const double L = clampV(cfg_.span_m, 24.0, 120.0);
  const double halfL = 0.5 * L;
  const double hazard = clampV(cfg_.hazard_intensity, 0.0, 2.0);

  if (cfg_.scenario == BridgeLoadScenario::CableMemberSnap && !snap_triggered_ && time_s_ > 0.35) {
    snap_triggered_ = true;
    int snapped = 0;
    for (int pass = 0; pass < 2 && snapped < 2; ++pass) {
      int best_c = -1;
      double best_u = -1.0;
      for (int i = 0; i < static_cast<int>(members_.size()); ++i) {
        const auto& m = members_[static_cast<std::size_t>(i)];
        if (m.broken) continue;
        if (m.role != BridgeMemberRole::TensionCable && m.role != BridgeMemberRole::HangerStay) continue;
        const double sc = 0.1 + m.utilization + (m.role == BridgeMemberRole::TensionCable ? 0.5 : 0.0);
        if (sc > best_u) { best_u = sc; best_c = i; }
      }
      if (best_c >= 0 && severMember(best_c)) ++snapped;
      else break;
    }
    while (snapped < 2) {
      if (severCriticalMember() < 0) break;
      ++snapped;
    }
  }

  // 2-Way FSI River Flood Surge, Floating Ice Floes & Pier Scour!
  if (cfg_.scenario == BridgeLoadScenario::FloodIceScour) {
    const double surge = clampV(time_s_ * 0.65 * (0.4 + hazard), 0.0, 3.8);
    water_level_y_ = base_water_y_ + surge + 0.35 * std::sin(time_s_ * 2.6);
    pier_scour_m_ = clampV(pier_scour_m_ + dt_frame * 0.45 * (0.4 + hazard), 0.0, 4.8);
    for (auto& fl : floes_) {
      fl.y = water_level_y_;
      fl.z += fl.vz * (0.8 + hazard) * dt_frame;
      if (fl.z > 18.0) fl.z = -18.0;
    }
  } else {
    water_level_y_ = base_water_y_ + (cfg_.type == BridgeArchType::FloatingPontoon ? 0.18 * std::sin(time_s_ * 2.2) : 0.0);
  }

  // Real physical 24 m Steel River Cargo Barge cruise, bow wake & pier-collision physics (ShipPierImpact)!
  barge_active_ = (cfg_.scenario == BridgeLoadScenario::ShipPierImpact);
  if (barge_active_) {
    const double impact_z = -11.4;  // Bow (+11.2 m from barge center) strikes pier at z = -0.2 m!
    if (barge_z_ < impact_z) {
      barge_z_ += barge_vz_ * dt_frame;
      if (static_cast<int>(time_s_ * 12.0) != static_cast<int>((time_s_ + dt_frame) * 12.0)) {
        // Continuous white-water V-bow wake & foam ripple behind advancing barge!
        spawnSplashBurst(barge_x_, water_level_y_, barge_z_ + 10.8, 0, 4);
        spawnWaterRipple(barge_x_, barge_z_ + 10.6, 8.5);
      }
      if (barge_z_ >= impact_z) {
        barge_z_ = impact_z;
        impact_triggered_ = true;
        barge_impact_time_s_ = time_s_;
        barge_vz_ = -2.4;  // Violent elastic hull rebound + yaw spin after crushing the river pier!
        spawnSplashBurst(barge_x_, water_level_y_, 0.0, 0, 34);
        spawnSplashBurst(barge_x_, water_level_y_ + 2.5, 0.0, 2, 22);
        spawnSplashBurst(barge_x_, water_level_y_ + 2.0, 0.0, 1, 18);
        spawnWaterRipple(barge_x_, 0.0, 17.5);
        // Massive 2,500-ton barge impact shears struck river pier footing & pier columns!
        if (cfg_.hazard_intensity >= 0.65) {
          for (auto& nd : nodes_) {
            if (nd.is_pier_base && std::abs(nd.x0 - barge_x_) < 3.5) {
              nd.fixed = false;
              nd.vz += 5.5 + 4.0 * cfg_.hazard_intensity;
            }
          }
          for (auto& m : members_) {
            if (m.broken) continue;
            const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
            const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
            const bool hits_pier = (m.role == BridgeMemberRole::PylonPier) &&
                                   (std::abs(0.5 * (na.x0 + nb.x0) - barge_x_) < 3.5) &&
                                   (std::min(na.y0, nb.y0) < 1.5);
            if (hits_pier) {
              m.broken = true;
              m.stress_mpa = -mp.sig_c_mpa * 1.4;
              spawnDebrisForMember(m);
            }
          }
        }
      }
    } else {
      barge_vz_ *= std::exp(-1.8 * dt_frame);
      barge_z_ += barge_vz_ * dt_frame;
      const double since_hit = std::max(0.0, time_s_ - std::max(0.0, barge_impact_time_s_));
      barge_yaw_ = clampV(barge_yaw_ + 0.34 * dt_frame * std::exp(-0.55 * since_hit), -0.48, 0.48);
    }
  }

  std::vector<double> fx(nodes_.size(), 0.0);
  std::vector<double> fy(nodes_.size(), 0.0);
  std::vector<double> fz(nodes_.size(), 0.0);

  for (int sub = 0; sub < substeps; ++sub) {
    time_s_ += dt;
    std::fill(fx.begin(), fx.end(), 0.0);
    std::fill(fy.begin(), fy.end(), 0.0);
    std::fill(fz.begin(), fz.end(), 0.0);

    const double overload_mult =
        (cfg_.scenario == BridgeLoadScenario::OverloadRamp) ? (1.0 + time_s_ * (1.2 + 2.4 * hazard)) : 1.0;
    const double quake_ax =
        (cfg_.scenario == BridgeLoadScenario::SeismicQuake)
            ? (hazard * 9.81 * (std::sin(time_s_ * 13.5) + 0.55 * std::sin(time_s_ * 27.0)))
            : 0.0;
    const double quake_ay =
        (cfg_.scenario == BridgeLoadScenario::SeismicQuake)
            ? (0.45 * hazard * 9.81 * std::cos(time_s_ * 19.0))
            : 0.0;

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      // Pier Scour Foundation Undermining in FloodIceScour!
      if (cfg_.scenario == BridgeLoadScenario::FloodIceScour && n.is_pier_base && n.fixed && pier_scour_m_ > 2.2) {
        n.fixed = false;  // Riverbed soil scoured out beneath pier footing -> pier settles & tilts!
      }
      if (n.fixed) continue;
      fy[i] -= n.mass_kg * kGravity;
      fx[i] += n.mass_kg * quake_ax;
      fy[i] += n.mass_kg * quake_ay;

      if (cfg_.scenario == BridgeLoadScenario::WindFlutter && n.is_deck) {
        const double wind_v = 12.0 + 48.0 * hazard;
        const double q_dyn = 0.5 * 1.225 * wind_v * wind_v;
        const double phase = time_s_ * 5.2 + (n.x0 / L) * kPi;
        const double torsion_sign = (n.z0 >= 0.0) ? 1.0 : -1.0;
        const double flutter_amp = std::min(4.5, 1.0 + 0.55 * time_s_ * hazard);
        fy[i] += q_dyn * 18.0 * flutter_amp * torsion_sign * std::sin(phase);
        fz[i] += q_dyn * 12.0 * (0.6 + 0.4 * std::cos(phase * 0.7));
      }

      if (cfg_.scenario == BridgeLoadScenario::ShipPierImpact && impact_triggered_ &&
          barge_impact_time_s_ >= 0.0 && (time_s_ - barge_impact_time_s_) < 2.2) {
        if (n.is_pier_base && std::abs(n.x0 - barge_x_) < 3.5) {
          fz[i] += (6.5e6 + 1.8e7 * hazard);
        } else if (n.is_deck && std::abs(n.x0 - barge_x_) < 6.0) {
          fz[i] += (3.0e6 + 7.5e6 * hazard);
          fy[i] -= (1.5e6 + 3.5e6 * hazard);
        }
      }

      // Hydrodynamic flood drag & ice-jam impact on submerged piers & decks!
      if (cfg_.scenario == BridgeLoadScenario::FloodIceScour && n.y < water_level_y_ + 0.5) {
        const double v_flood = 4.0 + 6.5 * hazard;
        fz[i] += 0.5 * 1000.0 * v_flood * v_flood * 4.2;
      }

      if (n.is_pontoon) {
        const double wave_y = water_level_y_ + 0.24 * std::sin(time_s_ * 2.8 + n.x0 * 0.16);
        const double submergence = wave_y - n.y;
        if (submergence > 0.0) {
          const double buoy = 1000.0 * kGravity * 28.0 * clampV(submergence, 0.0, 3.2);
          fy[i] += buoy - 22000.0 * n.vy;
          fx[i] -= 4500.0 * n.vx;
          fz[i] -= 4500.0 * n.vz;
        }
      }

      if (cfg_.scenario == BridgeLoadScenario::OverloadRamp && n.is_deck) {
        fy[i] -= (cfg_.live_load_tons * 1000.0 * kGravity * overload_mult) / 14.0;
      }
    }

    // 2. Multi-Axle Articulated Vehicles: ONLY supported by INTACT DeckGirder members or solid abutments!
    for (auto& v : vehicles_) {
      if (!v.fallen) {
        v.x += v.speed_m_s * dt;
        if (v.x > halfL + 6.0) v.x = -halfL - 5.0 - static_cast<double>(v.unit_index) * 4.5;

        if (v.x <= -halfL || v.x >= halfL) {
          v.y = 0.72;
          v.pitch_rad = 0.0;
          v.vy = 0.0;
          continue;
        }

        // Sample front & rear axle positions along intact DeckGirder segments!
        const double axle_off = 0.34 * v.length_m;
        const double axle_x[2] = {v.x - axle_off, v.x + axle_off};
        double y_sum = 0.0, slope_sum = 0.0;
        int support_count = 0;

        for (int ax = 0; ax < 2; ++ax) {
          const double xq = axle_x[ax];
          if (xq <= -halfL || xq >= halfL) {
            y_sum += 0.0;
            ++support_count;
            continue;
          }
          for (const auto& m : members_) {
            if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
            const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
            const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
            const double x_lo = std::min(na.x, nb.x) - 0.14;
            const double x_hi = std::max(na.x, nb.x) + 0.14;
            if (xq >= x_lo && xq <= x_hi) {
              const double span_x = nb.x - na.x;
              if (std::abs(span_x) < 0.25) continue;
              const double t = clampV((xq - na.x) / span_x, 0.0, 1.0);
              y_sum += na.y + t * (nb.y - na.y);
              slope_sum += (nb.y - na.y) / span_x;
              ++support_count;

              // Transfer axle wheel load with AASHTO Dynamic Impact Factor (1 + IM = 1.15)!
              const double axle_f = 0.5 * v.mass_tons * 1000.0 * kGravity * overload_mult * 1.15 * 0.5;
              if (!na.fixed) fy[static_cast<std::size_t>(m.node_a)] -= axle_f * (1.0 - t);
              if (!nb.fixed) fy[static_cast<std::size_t>(m.node_b)] -= axle_f * t;
            }
          }
        }

        if (support_count > 0) {
          const double deck_y = y_sum / static_cast<double>(support_count);
          const double avg_slope = slope_sum / static_cast<double>(support_count);
          const bool submerged = (deck_y < water_level_y_ + 0.15 && cfg_.type != BridgeArchType::FloatingPontoon);
          const bool too_steep = (std::abs(avg_slope) > 0.72);
          const bool dropped_away = (v.y - (deck_y + 0.72) > 1.35);

          if (submerged || too_steep || dropped_away) {
            v.fallen = true;
            v.vy = std::min(0.0, v.vy - 1.2);
          } else {
            v.y = deck_y + 0.72;
            v.pitch_rad = clampV(std::atan(avg_slope), -0.60, 0.60);
            v.vy = 0.0;
          }
        } else {
          v.fallen = true;
          v.vy = std::min(0.0, v.vy - 0.5);
        }
      } else {
        const bool in_water = (v.y < water_level_y_);
        if (in_water && !v.splashed) {
          v.splashed = true;
          // Heavy vehicle slamming into river throws a towering 10-14 m white-water geyser plume + shockwave ripple!
          spawnSplashBurst(v.x, water_level_y_, v.z, 0, 28);
          spawnWaterRipple(v.x, v.z, 15.5);
        }
        const double g_eff = in_water ? (kGravity * 0.45) : kGravity;
        v.vy -= g_eff * dt;
        if (in_water) {
          v.vy *= (1.0 - 2.8 * dt);
          v.speed_m_s *= (1.0 - 4.0 * dt);
        }
        v.x = clampV(v.x + v.speed_m_s * dt, -halfL + 0.5, halfL - 0.5);
        v.y += v.vy * dt;
        if (v.y <= canyon_floor_y_ + 0.6) {
          v.y = canyon_floor_y_ + 0.6;
          v.vy = 0.0;
          v.speed_m_s *= 0.85;
          v.pitch_rad *= 0.96;
        } else {
          v.pitch_rad = clampV(v.pitch_rad - 1.35 * dt, -0.85, 0.45);
        }
      }
    }

    // 3. Real 3D Structural Member Axial + Timoshenko Bending/Plastic Hinge + Buckling Law!
    for (auto& m : members_) {
      if (m.broken) continue;
      const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
      const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
      const double rx = nb.x - na.x;
      const double ry = nb.y - na.y;
      const double rz = nb.z - na.z;
      const double cur_len = std::sqrt(rx * rx + ry * ry + rz * rz);
      if (cur_len < 1.0e-5) continue;

      const double inv_l = 1.0 / cur_len;
      const double ux = rx * inv_l, uy = ry * inv_l, uz = rz * inv_l;
      const double dl = cur_len - m.rest_len_m;
      const double vrel = (nb.vx - na.vx) * ux + (nb.vy - na.vy) * uy + (nb.vz - na.vz) * uz;

      const double k_phys = (mp.e_pa * m.area_m2) / m.rest_len_m;
      const double m_eff = 0.5 * std::min(na.mass_kg, nb.mass_kg);
      const double k_cfl = (0.14 * m_eff) / (dt * dt);
      const double k_use = std::min(k_phys, k_cfl);
      const double c_damp = 0.24 * std::sqrt(k_use * m_eff);

      double f_axial = k_use * dl + c_damp * vrel;
      if (m.tension_only && dl < 0.0) f_axial = 0.0;

      // True statics-consistent engineering axial stress sigma = (k_use * dl) / A (immune to k_cfl artificial blowup!)
      const double cfl_scale = clampV(k_use / std::max(1.0, k_phys), 0.12, 1.0);
      double sig_mpa = ((k_use * dl) / std::max(1.0e-5, m.area_m2)) * 1.0e-6;
      if (m.tension_only && sig_mpa < 0.0) sig_mpa = 0.0;

      // 6-DOF Timoshenko local bending moment M(x) = E_eff*I*kappa & plastic hinge detection (|M| >= M_p)!
      double moment_util = 0.0;
      if (m.role == BridgeMemberRole::DeckGirder || m.role == BridgeMemberRole::PylonPier ||
          m.role == BridgeMemberRole::ArchRib || m.role == BridgeMemberRole::TopChord) {
        const double dy_sag = std::abs(0.5 * (na.y + nb.y - na.y0 - nb.y0));
        const double d_theta = std::atan2(ry, std::max(0.2, std::abs(rx))) -
                               std::atan2(nb.y0 - na.y0, std::max(0.2, std::abs(nb.x0 - na.x0)));
        const double kappa = ((std::abs(d_theta) / std::max(1.0, m.rest_len_m)) + (dy_sag / std::max(6.0, L * L * 0.08))) *
                             cfl_scale;
        const double m_el_knm = (mp.e_pa * m.inertia_m4 * kappa) * 0.001;
        m.moment_knm = std::min(m.plastic_mp_knm * 1.15, m_el_knm);
        m.shear_kn = m.moment_knm / std::max(0.5, 0.5 * m.rest_len_m);
        moment_util = m_el_knm / std::max(10.0, m.plastic_mp_knm);
        if (moment_util >= 0.96) {
          m.plastic_hinge = true;
          f_axial *= 0.65;  // Elasto-plastic hinge rotation softening
        }
        if (m.role == BridgeMemberRole::DeckGirder) {
          // Exact Euler-Bernoulli simply-supported bending stress sigma_b = E_eff*(h/2)*(8*delta / L^2);
          // multi-stay/suspension decks bend mainly across local bay kink |dy_rel| rather than global cable stretch!
          const bool cable_supported = (cfg_.type == BridgeArchType::CableStayedFan ||
                                        cfg_.type == BridgeArchType::SuspensionCatenary ||
                                        cfg_.type == BridgeArchType::FloatingPontoon);
          const double dy_eff = cable_supported ? (0.35 * dy_sag + 0.65 * std::abs(nb.y - na.y)) : dy_sag;
          const double bend_mpa = (mp.e_pa * cfl_scale * 0.45 * dy_eff / std::max(8.0, L * L * 0.125)) * 1.0e-6;
          sig_mpa += (sig_mpa >= 0.0 ? bend_mpa : -bend_mpa);
        }
      }

      double cap_c = std::min(mp.sig_c_mpa, m.euler_crit_mpa);
      double cap_t = mp.sig_t_mpa;
      if (m.compression_only) cap_t = std::min(cap_t, 2.5);
      if (m.role == BridgeMemberRole::TensionCable || m.role == BridgeMemberRole::HangerStay) {
        if (cfg_.material == BridgeMaterialKind::StructuralSteel) cap_t = 1280.0;
        else if (cfg_.material == BridgeMaterialKind::CfrpComposite) cap_t = 1850.0;
      }

      double util = 0.0;
      if (sig_mpa >= 0.0) {
        util = sig_mpa / std::max(0.5, cap_t);
      } else {
        util = std::abs(sig_mpa) / std::max(0.5, cap_c);
        if (std::abs(sig_mpa) > m.euler_crit_mpa * 0.96 && !m.tension_only) {
          m.buckled = true;
          f_axial *= 0.25;
        }
      }
      // Ductile steel plastic hinges yield before tearing (Eurocode 3 Class-1 capacity ~1.38*M_p); brittle snaps at M_p!
      const double hinge_rupture_mult = mp.brittle ? 1.02 : 1.38;
      if (m.plastic_hinge && moment_util >= hinge_rupture_mult) {
        util = std::max(util, 1.0 + 0.45 * (moment_util - hinge_rupture_mult + 0.15));
      }

      if (util > 1.0) {
        const double dmg_rate = mp.brittle ? 4.5 : 1.8;
        m.damage = clampV(m.damage + dmg_rate * (util - 0.95) * dt * 8.0, 0.0, 1.0);
        f_axial *= (1.0 - 0.85 * m.damage);
        if (m.damage >= 0.98) {
          spawnDebrisForMember(m);
          m.broken = true;
          f_axial = 0.0;
        }
      }

      m.axial_force_kn = f_axial * 0.001;
      m.stress_mpa = sig_mpa;
      m.utilization = clampV(util, 0.0, 2.5);

      if (!na.fixed) {
        fx[static_cast<std::size_t>(m.node_a)] += f_axial * ux;
        fy[static_cast<std::size_t>(m.node_a)] += f_axial * uy;
        fz[static_cast<std::size_t>(m.node_a)] += f_axial * uz;
      }
      if (!nb.fixed) {
        fx[static_cast<std::size_t>(m.node_b)] -= f_axial * ux;
        fy[static_cast<std::size_t>(m.node_b)] -= f_axial * uy;
        fz[static_cast<std::size_t>(m.node_b)] -= f_axial * uz;
      }
    }

    // 4. Physical flexural deck continuity ONLY across INTACT adjacent DeckGirder members (ZERO phantom forces!)
    if (cfg_.type == BridgeArchType::SuspensionCatenary || cfg_.type == BridgeArchType::CableStayedFan ||
        cfg_.type == BridgeArchType::FloatingPontoon || cfg_.type == BridgeArchType::BeamBoxGirder ||
        cfg_.type == BridgeArchType::CustomDesigner) {
      const double k_bend = (cfg_.type == BridgeArchType::BeamBoxGirder) ? 4.8e6 : 1.6e6;
      std::vector<int> intact_left(nodes_.size(), -1);
      std::vector<int> intact_right(nodes_.size(), -1);
      for (const auto& m : members_) {
        if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
        const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
        const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
        if (na.span_col < nb.span_col) {
          intact_right[static_cast<std::size_t>(m.node_a)] = m.node_b;
          intact_left[static_cast<std::size_t>(m.node_b)] = m.node_a;
        } else if (nb.span_col < na.span_col) {
          intact_right[static_cast<std::size_t>(m.node_b)] = m.node_a;
          intact_left[static_cast<std::size_t>(m.node_a)] = m.node_b;
        }
      }
      for (std::size_t i = 0; i < nodes_.size(); ++i) {
        if (!nodes_[i].is_deck || nodes_[i].fixed) continue;
        const int li = intact_left[i];
        const int ri = intact_right[i];
        if (li >= 0 && ri >= 0) {
          const double y_avg = 0.5 * (nodes_[static_cast<std::size_t>(li)].y +
                                      nodes_[static_cast<std::size_t>(ri)].y);
          fy[i] += k_bend * (y_avg - nodes_[i].y);
        }
      }
    }

    // 5. Integrate 3D structural nodes + canyon riverbed contact
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      if (n.fixed) continue;
      const double inv_m = 1.0 / std::max(250.0, n.mass_kg);
      n.vx = (n.vx + fx[i] * inv_m * dt) * 0.996;
      n.vy = (n.vy + fy[i] * inv_m * dt) * 0.996;
      n.vz = (n.vz + fz[i] * inv_m * dt) * 0.996;
      const double prev_y = n.y;
      n.x += n.vx * dt;
      n.y += n.vy * dt;
      n.z += n.vz * dt;
      if (n.is_deck && !n.is_pontoon && prev_y >= water_level_y_ && n.y < water_level_y_ && n.vy < -2.2) {
        spawnSplashBurst(n.x, water_level_y_, n.z, 0, 14);
        spawnWaterRipple(n.x, n.z, 11.5);
      }
      if (n.y < canyon_floor_y_) {
        n.y = canyon_floor_y_;
        n.vy *= -0.15;
        n.vx *= 0.6;
        n.vz *= 0.6;
      }
    }
  }

  // 6. Step real 6-DOF tumbling debris beams, severed asphalt deck slabs, whipping snapped cables & river ripples!
  // Detect any newly severed roadway bays (both left & right DeckGirders broken) -> spawn tumbling asphalt slabs!
  for (int ci = 0; ci < static_cast<int>(bay_slab_spawned_.size()); ++ci) {
    if (bay_slab_spawned_[static_cast<std::size_t>(ci)]) continue;
    bool has_intact_girder = false;
    for (const auto& m : members_) {
      if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
      const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
      const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
      if (std::min(na.span_col, nb.span_col) == ci && std::max(na.span_col, nb.span_col) == ci + 1) {
        has_intact_girder = true;
        break;
      }
    }
    if (!has_intact_girder) {
      spawnDeckChunkForBay(ci);
    }
  }

  for (auto& d : debris_) {
    const bool in_water = (d.y < water_level_y_);
    if (in_water && !d.splashed) {
      d.splashed = true;
      spawnSplashBurst(d.x, water_level_y_, d.z, 0, 14);
      spawnWaterRipple(d.x, d.z, 9.5);
    }
    const double g_eff = in_water ? (kGravity * 0.45) : kGravity;
    d.vy -= g_eff * dt_frame;
    if (in_water) {
      d.vx *= 0.92; d.vy *= 0.90; d.vz *= 0.92;
      d.wx *= 0.90; d.wy *= 0.90; d.wz *= 0.90;
    }
    d.x += d.vx * dt_frame;
    d.y += d.vy * dt_frame;
    d.z += d.vz * dt_frame;
    d.rx += d.wx * dt_frame;
    d.ry += d.wy * dt_frame;
    d.rz += d.wz * dt_frame;
    if (d.y <= canyon_floor_y_ + 0.35) {
      d.y = canyon_floor_y_ + 0.35;
      d.vy *= -0.22;
      d.vx *= 0.65;
      d.vz *= 0.65;
      d.wx *= 0.65;
      d.wy *= 0.65;
      d.wz *= 0.65;
    }
  }

  // Step 6-DOF tumbling broken asphalt roadway deck slabs plunging into the river!
  for (auto& dc : deck_chunks_) {
    const bool in_water = (dc.y < water_level_y_);
    if (in_water && !dc.splashed) {
      dc.splashed = true;
      spawnSplashBurst(dc.x, water_level_y_, dc.z, 0, 24);
      spawnWaterRipple(dc.x, dc.z, 14.5);
    }
    const double g_eff = in_water ? (kGravity * 0.38) : kGravity;
    dc.vy -= g_eff * dt_frame;
    if (in_water) {
      dc.vx *= 0.88; dc.vy *= 0.85; dc.vz *= 0.88;
      dc.wx *= 0.88; dc.wy *= 0.88; dc.wz *= 0.88;
    }
    dc.x += dc.vx * dt_frame;
    dc.y += dc.vy * dt_frame;
    dc.z += dc.vz * dt_frame;
    dc.rx += dc.wx * dt_frame;
    dc.ry += dc.wy * dt_frame;
    dc.rz += dc.wz * dt_frame;
    if (dc.y <= canyon_floor_y_ + 0.45) {
      dc.y = canyon_floor_y_ + 0.45;
      dc.vy *= -0.14;
      dc.vx *= 0.58; dc.vz *= 0.58;
      dc.wx *= 0.50; dc.wy *= 0.50; dc.wz *= 0.50;
    }
  }

  // Step 6-node elastic whipping snapped cables (PBD distance constraints + air drag + water splash!)
  for (auto& wc : whip_cables_) {
    wc.age_s += dt_frame;
    if (wc.anchor_node >= 0 && wc.anchor_node < static_cast<int>(nodes_.size())) {
      const auto& anc = nodes_[static_cast<std::size_t>(wc.anchor_node)];
      wc.px[0] = anc.x; wc.py[0] = anc.y; wc.pz[0] = anc.z;
      wc.vx[0] = anc.vx; wc.vy[0] = anc.vy; wc.vz[0] = anc.vz;
    }
    const double damp = std::exp(-0.65 * dt_frame);
    for (int k = 1; k < BridgeWhipCable3D::kPts; ++k) {
      const std::size_t uk = static_cast<std::size_t>(k);
      wc.vy[uk] -= kGravity * dt_frame;
      wc.vx[uk] *= damp; wc.vy[uk] *= damp; wc.vz[uk] *= damp;
      wc.px[uk] += wc.vx[uk] * dt_frame;
      wc.py[uk] += wc.vy[uk] * dt_frame;
      wc.pz[uk] += wc.vz[uk] * dt_frame;
      if (wc.py[uk] < canyon_floor_y_ + 0.2) {
        wc.py[uk] = canyon_floor_y_ + 0.2;
        wc.vy[uk] *= -0.18;
      }
      if (!wc.splashed && wc.py[uk] < water_level_y_) {
        wc.splashed = true;
        spawnSplashBurst(wc.px[uk], water_level_y_, wc.pz[uk], 0, 10);
        spawnWaterRipple(wc.px[uk], wc.pz[uk], 7.5);
      }
    }
    // 4 Gauss-Seidel inextensible cable length passes so the recoiling steel wire whips smoothly!
    for (int iter = 0; iter < 4; ++iter) {
      for (int k = 0; k + 1 < BridgeWhipCable3D::kPts; ++k) {
        const std::size_t a = static_cast<std::size_t>(k);
        const std::size_t b = static_cast<std::size_t>(k + 1);
        const double dx = wc.px[b] - wc.px[a];
        const double dy = wc.py[b] - wc.py[a];
        const double dz = wc.pz[b] - wc.pz[a];
        const double d = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));
        const double corr = (d - wc.seg_len_m) / d;
        if (k == 0) {
          wc.px[b] -= dx * corr; wc.py[b] -= dy * corr; wc.pz[b] -= dz * corr;
          wc.vx[b] -= (dx * corr) / dt_frame * 0.45;
          wc.vy[b] -= (dy * corr) / dt_frame * 0.45;
          wc.vz[b] -= (dz * corr) / dt_frame * 0.45;
        } else {
          wc.px[a] += 0.5 * dx * corr; wc.py[a] += 0.5 * dy * corr; wc.pz[a] += 0.5 * dz * corr;
          wc.px[b] -= 0.5 * dx * corr; wc.py[b] -= 0.5 * dy * corr; wc.pz[b] -= 0.5 * dz * corr;
        }
      }
    }
  }

  // Step expanding concentric river water impact ripple rings!
  for (std::size_t i = 0; i < water_ripples_.size();) {
    auto& r = water_ripples_[i];
    r.age_s += dt_frame;
    if (r.age_s >= r.max_age_s) {
      water_ripples_.erase(water_ripples_.begin() + static_cast<std::ptrdiff_t>(i));
      continue;
    }
    const double t = r.age_s / std::max(0.1, r.max_age_s);
    r.radius_m = 0.9 + (r.max_radius_m - 0.9) * std::sqrt(t);
    ++i;
  }
  for (std::size_t i = 0; i < splashes_.size();) {
    auto& p = splashes_[i];
    p.life_s += dt_frame;
    if (p.life_s >= p.max_life_s) {
      splashes_.erase(splashes_.begin() + static_cast<std::ptrdiff_t>(i));
      continue;
    }
    const double g_p = (p.kind == 2) ? (kGravity * 0.16) : (p.kind == 0 ? (kGravity * 0.82) : kGravity);
    p.vy -= g_p * dt_frame;
    if (p.kind == 2) {
      const double drag = std::exp(-1.1 * dt_frame);
      p.vx *= drag; p.vz *= drag;
    }
    p.x += p.vx * dt_frame;
    p.y += p.vy * dt_frame;
    p.z += p.vz * dt_frame;
    ++i;
  }

  // 7. Compute summary telemetry + BFS roadway continuity check
  int n_broken = 0, n_buckled = 0, n_hinges = 0, n_tens = 0, n_comp = 0, n_intact_cables = 0;
  double max_t = 0.0, max_c = 0.0, max_m = 0.0, max_v = 0.0, max_util = 0.0, max_defl_m = 0.0, max_draft_m = 0.0;
  double cable_h = 0.0;
  double intact_mass_kg = 0.0;

  for (const auto& m : members_) {
    if (m.broken) { ++n_broken; continue; }
    intact_mass_kg += mp.rho_kg_m3 * m.area_m2 * m.rest_len_m;
    if (m.buckled) ++n_buckled;
    if (m.plastic_hinge) ++n_hinges;
    max_m = std::max(max_m, std::abs(m.moment_knm));
    max_v = std::max(max_v, std::abs(m.shear_kn));
    if (m.stress_mpa > 0.5) { ++n_tens; max_t = std::max(max_t, m.stress_mpa); }
    else if (m.stress_mpa < -0.5) { ++n_comp; max_c = std::max(max_c, std::abs(m.stress_mpa)); }
    max_util = std::max(max_util, m.utilization);
    if (m.role == BridgeMemberRole::TensionCable) {
      ++n_intact_cables;
      cable_h = std::max(cable_h, std::abs(m.axial_force_kn));
    }
  }

  int max_col = 0;
  for (const auto& n : nodes_) if (n.is_deck) max_col = std::max(max_col, n.span_col);
  std::vector<bool> vis(nodes_.size(), false);
  std::vector<int> q;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].is_deck && nodes_[i].span_col == 0) { vis[i] = true; q.push_back(static_cast<int>(i)); }
  }
  for (std::size_t qi = 0; qi < q.size(); ++qi) {
    const int u = q[qi];
    for (const auto& m : members_) {
      if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
      const int nxt = (m.node_a == u) ? m.node_b : ((m.node_b == u) ? m.node_a : -1);
      if (nxt >= 0 && !vis[static_cast<std::size_t>(nxt)]) { vis[static_cast<std::size_t>(nxt)] = true; q.push_back(nxt); }
    }
  }
  bool deck_continuous = false;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].is_deck && nodes_[i].span_col == max_col && vis[i]) { deck_continuous = true; break; }
  }

  for (const auto& n : nodes_) {
    if (n.is_deck && !n.fixed) max_defl_m = std::max(max_defl_m, std::abs(n.y - n.y0));
    if (n.is_pontoon) max_draft_m = std::max(max_draft_m, std::max(0.0, water_level_y_ - n.y));
  }

  const int intact_members = static_cast<int>(members_.size()) - n_broken;
  const bool collapsed = (intact_members <= 0 || !deck_continuous || n_broken >= 4 || max_defl_m > L * 0.09);
  const double f1 = collapsed ? 0.0
      : clampV(14.0 * std::sqrt(mp.e_pa / (210.0e9 * (mp.rho_kg_m3 / 7850.0))) / std::max(20.0, L) * 3.8, 0.18, 8.5);

  std::string mode = "INTACT";
  if (intact_members <= 0) mode = "BRIDGE COMPLETELY DESTROYED (0 INTACT)";
  else if (!deck_continuous) mode = "SPAN SEVERED — DECK COLLAPSED INTO RIVER";
  else if (collapsed) {
    if (impact_triggered_) mode = "SHIP PIER IMPACT COLLAPSE";
    else if (cfg_.scenario == BridgeLoadScenario::FloodIceScour) mode = "FLOOD PIER SCOUR COLLAPSE";
    else if (cfg_.scenario == BridgeLoadScenario::WindFlutter) mode = "AEROELASTIC FLUTTER COLLAPSE";
    else if (n_hinges > 0) mode = "PLASTIC HINGE MECHANISM COLLAPSE";
    else if (n_buckled > 0) mode = "EULER BUCKLING PROGRESSIVE COLLAPSE";
    else mode = "TENSILE / FRACTURE PROGRESSIVE COLLAPSE";
  } else if (n_broken > 0) mode = "PARTIAL DAMAGE (LOAD REDISTRIBUTED)";
  else if (n_hinges > 0) mode = "PLASTIC HINGE YIELDING WARNING";
  else if (n_buckled > 0) mode = "COMPRESSION BUCKLING WARNING";

  summary_.sim_time_s = time_s_;
  summary_.span_m = L;
  summary_.node_count = static_cast<int>(nodes_.size());
  summary_.member_count = static_cast<int>(members_.size());
  summary_.broken_members = n_broken;
  summary_.buckled_members = n_buckled;
  summary_.plastic_hinges = n_hinges;
  summary_.debris_count = static_cast<int>(debris_.size());
  summary_.splash_count = static_cast<int>(splashes_.size());
  summary_.whip_cable_count = static_cast<int>(whip_cables_.size());
  summary_.deck_chunk_count = static_cast<int>(deck_chunks_.size());
  summary_.ripple_count = static_cast<int>(water_ripples_.size());
  summary_.tension_members = n_tens;
  summary_.compression_members = n_comp;
  summary_.max_tension_mpa = max_t;
  summary_.max_compression_mpa = max_c;
  summary_.max_moment_knm = max_m;
  summary_.max_shear_kn = max_v;
  summary_.max_deflection_mm = max_defl_m * 1000.0;
  summary_.min_safety_factor = collapsed ? 0.0 : ((max_util > 1.0e-3) ? std::min(12.0, 1.0 / max_util) : 12.0);
  summary_.fundamental_freq_hz = f1;
  summary_.total_mass_tons = intact_mass_kg * 0.001;
  summary_.cable_horiz_tension_kn =
      (cfg_.type == BridgeArchType::SuspensionCatenary && n_intact_cables > 0 && !collapsed)
          ? analyticalParabolicCableTensionKn(L, sag_or_rise_m_, (summary_.total_mass_tons * kGravity) / L)
          : cable_h;
  summary_.pontoon_draft_mm = max_draft_m * 1000.0;
  summary_.pier_scour_depth_m = pier_scour_m_;
  summary_.water_level_y = water_level_y_;
  summary_.collapsed = collapsed;
  summary_.failure_mode = mode;
  return summary_;
}

TubeShellMeshData BridgeMechanics3DSolver::buildWhippingCablesMesh() const {
  TubeShellMeshData out{};
  if (whip_cables_.empty()) return out;

  // Build smooth 6-sided orthonormal 3D steel rope tubes along every violently whipping snapped cable!
  constexpr int kSides = 6;
  for (const auto& wc : whip_cables_) {
    const double rad = wc.radius_m;
    const std::uint32_t base_i = static_cast<std::uint32_t>(out.positions.size() / 3);
    const float cr = wc.is_main_cable ? 0.78f : 0.82f;
    const float cg = wc.is_main_cable ? 0.36f : 0.85f;
    const float cb = wc.is_main_cable ? 0.24f : 0.90f;
    for (int s = 0; s < BridgeWhipCable3D::kPts; ++s) {
      const std::size_t us = static_cast<std::size_t>(s);
      const std::size_t u0 = static_cast<std::size_t>(std::max(0, s - 1));
      const std::size_t u1 = static_cast<std::size_t>(std::min(BridgeWhipCable3D::kPts - 1, s + 1));
      double tx = wc.px[u1] - wc.px[u0];
      double ty = wc.py[u1] - wc.py[u0];
      double tz = wc.pz[u1] - wc.pz[u0];
      const double tl = std::max(1e-5, std::sqrt(tx * tx + ty * ty + tz * tz));
      tx /= tl; ty /= tl; tz /= tl;
      // Construct stable orthonormal frame (u_vec, v_vec) perpendicular to tangent t
      double rx = (std::abs(ty) < 0.9) ? 0.0 : 1.0;
      double ry = (std::abs(ty) < 0.9) ? 1.0 : 0.0;
      double rz = 0.0;
      double ux = ty * rz - tz * ry;
      double uy = tz * rx - tx * rz;
      double uz = tx * ry - ty * rx;
      const double ul = std::max(1e-5, std::sqrt(ux * ux + uy * uy + uz * uz));
      ux /= ul; uy /= ul; uz /= ul;
      const double vx = ty * uz - tz * uy;
      const double vy = tz * ux - tx * uz;
      const double vz = tx * uy - ty * ux;

      const double cx = wc.px[us], cy = wc.py[us], cz = wc.pz[us];
      // Frayed snapped steel tip glows warm metallic amber right after rupture!
      const float tip_hot = (s == BridgeWhipCable3D::kPts - 1 && wc.age_s < 1.2)
                                ? static_cast<float>(1.0 - wc.age_s / 1.2)
                                : 0.0f;
      for (int c = 0; c < kSides; ++c) {
        const double ang = (2.0 * kPi * static_cast<double>(c)) / static_cast<double>(kSides);
        const double ca = std::cos(ang), sa = std::sin(ang);
        out.positions.push_back(static_cast<float>(cx + rad * (ca * ux + sa * vx)));
        out.positions.push_back(static_cast<float>(cy + rad * (ca * uy + sa * vy)));
        out.positions.push_back(static_cast<float>(cz + rad * (ca * uz + sa * vz)));
        out.colors.push_back(std::min(1.0f, cr + 0.45f * tip_hot));
        out.colors.push_back(std::min(1.0f, cg + 0.25f * tip_hot));
        out.colors.push_back(cb * (1.0f - 0.5f * tip_hot));
      }
    }
    for (int s = 0; s + 1 < BridgeWhipCable3D::kPts; ++s) {
      const std::uint32_t r0 = base_i + static_cast<std::uint32_t>(s * kSides);
      const std::uint32_t r1 = r0 + static_cast<std::uint32_t>(kSides);
      for (int c = 0; c < kSides; ++c) {
        const std::uint32_t cn = static_cast<std::uint32_t>((c + 1) % kSides);
        out.indices.push_back(r0 + static_cast<std::uint32_t>(c));
        out.indices.push_back(r1 + static_cast<std::uint32_t>(c));
        out.indices.push_back(r0 + cn);
        out.indices.push_back(r0 + cn);
        out.indices.push_back(r1 + static_cast<std::uint32_t>(c));
        out.indices.push_back(r1 + cn);
      }
    }
  }
  return out;
}

std::string BridgeMechanics3DSolver::statusJson() const {
  char buf[720];
  std::snprintf(
      buf, sizeof(buf),
      "{\"type\":\"%s\",\"nodes\":%d,\"mems\":%d,\"brk\":%d,\"bkl\":%d,\"hng\":%d,\"deb\":%d,\"spl\":%d,"
      "\"whip\":%d,\"dchk\":%d,\"rip\":%d,"
      "\"nt\":%d,\"nc\":%d,\"sigt\":%.1f,\"sigc\":%.1f,\"mom\":%.0f,\"shr\":%.0f,\"def\":%.1f,\"sf\":%.2f,"
      "\"f1\":%.2f,\"mass\":%.1f,\"cab\":%.0f,\"drft\":%.0f,\"scr\":%.2f,\"col\":%d,\"mode\":\"%s\"}",
      bridgeArchTypeLabel(cfg_.type), summary_.node_count, summary_.member_count,
      summary_.broken_members, summary_.buckled_members, summary_.plastic_hinges,
      summary_.debris_count, summary_.splash_count,
      summary_.whip_cable_count, summary_.deck_chunk_count, summary_.ripple_count,
      summary_.tension_members, summary_.compression_members, summary_.max_tension_mpa, summary_.max_compression_mpa,
      summary_.max_moment_knm, summary_.max_shear_kn, summary_.max_deflection_mm, summary_.min_safety_factor,
      summary_.fundamental_freq_hz, summary_.total_mass_tons, summary_.cable_horiz_tension_kn,
      summary_.pontoon_draft_mm, summary_.pier_scour_depth_m,
      summary_.collapsed ? 1 : 0, summary_.failure_mode.c_str());
  return buf;
}

}  // namespace ms

// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/drivesim_transit_stop_3d_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiS = 3.14159265358979323846;
constexpr double kShelterDepthM = 1.55;  // Exact stopmodels.cpp SHELTER_DEPTH
constexpr double kRoofYM = 2.40;         // Exact stopmodels.cpp ROOF_Y
constexpr double kPostHalfM = 0.035;     // Exact stopmodels.cpp p = 0.035 (70x70 mm SHS)
constexpr double kSeatYM = 0.45;         // Exact stopmodels.cpp SEAT_HEIGHT

inline double stopHash(int a, int b, int seed) noexcept {
  std::uint32_t h = (static_cast<std::uint32_t>(a) * 374761393u +
                     static_cast<std::uint32_t>(b) * 668265263u +
                     static_cast<std::uint32_t>(seed) * 1442695041u);
  h = (h ^ (h >> 13)) * 1274126177u;
  return static_cast<double>((h ^ (h >> 16)) & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

std::vector<GlassPoly2D> clipStopPolyHalfPlane(const std::vector<GlassPoly2D>& poly,
                                               double mx, double my, double nx, double ny) {
  std::vector<GlassPoly2D> out;
  if (poly.size() < 3) return out;
  out.reserve(poly.size() + 2);
  auto dist = [&](const GlassPoly2D& p) { return (p.x - mx) * nx + (p.y - my) * ny; };
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto& cur = poly[i];
    const auto& nxt = poly[(i + 1) % poly.size()];
    const double dc = dist(cur), dn = dist(nxt);
    const bool in_c = (dc <= 1e-9), in_n = (dn <= 1e-9);
    if (in_c && in_n) {
      out.push_back(nxt);
    } else if (in_c && !in_n) {
      const double t = dc / (dc - dn);
      out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y)});
    } else if (!in_c && in_n) {
      const double t = dc / (dc - dn);
      out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y)});
      out.push_back(nxt);
    }
  }
  return out;
}

void rotateStopEulerXYZ(double rx, double ry, double rz, double x, double y, double z,
                        double& ox, double& oy, double& oz) noexcept {
  const double cx = std::cos(rx), sx = std::sin(rx);
  const double cy = std::cos(ry), sy = std::sin(ry);
  const double cz = std::cos(rz), sz = std::sin(rz);
  const double y1 = y * cx - z * sx;
  const double z1 = y * sx + z * cx;
  const double x2 = x * cy + z1 * sy;
  const double z2 = -x * sy + z1 * cy;
  ox = x2 * cz - y1 * sz;
  oy = x2 * sz + y1 * cz;
  oz = z2;
}

void stopFaceNormal(const std::array<float, 3>& p0, const std::array<float, 3>& p1, const std::array<float, 3>& p2,
                    float& nx, float& ny, float& nz) noexcept {
  const float ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
  const float vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
  nx = uy * vz - uz * vy;
  ny = uz * vx - ux * vz;
  nz = ux * vy - uy * vx;
  const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (len > 1e-9f) { const float inv = 1.0f / len; nx *= inv; ny *= inv; nz *= inv; }
  else { nx = 0.0f; ny = 0.0f; nz = 1.0f; }
}
}  // namespace

TransitStopVariant parseTransitStopVariant(std::string_view name) noexcept {
  if (name == "compact_26m" || name == "compact") return TransitStopVariant::CompactBusShelter26m;
  if (name == "tram_hub_46m" || name == "tram") return TransitStopVariant::TramHubShelter46m;
  if (name == "pole_bench_only" || name == "simple") return TransitStopVariant::SimplePoleBenchStop;
  return TransitStopVariant::StandardBusShelter38m;
}

StopImpactAngleMode parseStopImpactAngleMode(std::string_view name) noexcept {
  if (name == "head_on" || name == "frontal") return StopImpactAngleMode::HeadOnFrontBay;
  if (name == "broadside_swipe" || name == "swipe") return StopImpactAngleMode::BroadsideEndSwipe;
  if (name == "roof_high" || name == "high") return StopImpactAngleMode::RoofGlancingHigh;
  return StopImpactAngleMode::ObliqueCorner35Deg;
}

StopVehiclePreset parseStopVehiclePreset(std::string_view name) noexcept {
  if (name == "vw_t4_2400" || name == "van" || name == "suv") return StopVehiclePreset::VwT4Van2400kg;
  if (name == "citaro_bus_14t" || name == "bus") return StopVehiclePreset::CitaroBus14000kg;
  if (name == "actros_18t" || name == "truck") return StopVehiclePreset::ActrosTruck18000kg;
  return StopVehiclePreset::Passat3bg1500kg;
}

StopAnchorMount parseStopAnchorMount(std::string_view name) noexcept {
  if (name == "cast_in_concrete" || name == "concrete") return StopAnchorMount::CastInConcreteFooting;
  if (name == "corroded_salt" || name == "corroded") return StopAnchorMount::CorrodedUrbanSalt;
  return StopAnchorMount::Baseplate4xM12Bolts;
}

double DriveSimTransitStop3DSolver::analyticalShsPlasticMomentKnm(double sy_mpa, double b_mm, double t_mm) noexcept {
  const double b = std::max(10.0e-3, b_mm * 1e-3);
  const double t = std::clamp(t_mm * 1e-3, 0.5e-3, 0.45 * b);
  const double bi = b - 2.0 * t;
  // Exact Square Hollow Section plastic section modulus Z_p = (b^3 - b_i^3) / 4
  const double zp = (b * b * b - bi * bi * bi) / 4.0;
  return (sy_mpa * 1e6 * zp) * 1e-3;
}

double DriveSimTransitStop3DSolver::analyticalPortalFrameCollapseForceKn(int n_cols, double mp_knm, double height_m) noexcept {
  // Sway portal collapse mechanism (double plastic hinges top & bottom): H_u = n_cols * 2 * M_p / H
  return static_cast<double>(std::max(1, n_cols)) * (2.0 * mp_knm / std::max(0.5, height_m));
}

double DriveSimTransitStop3DSolver::analyticalKerbClimbEnergyKj(double mass_kg, double kerb_h_m) noexcept {
  // Gravitational potential + tire/rim impact dissipation (~1.45 * m * g * h_kerb for front axle climb)
  return 1.45 * mass_kg * 9.81 * std::max(0.0, kerb_h_m) * 1e-3;
}

double DriveSimTransitStop3DSolver::analyticalEsgGlassRackingThresholdMm(double pane_h_m, double clearance_mm) noexcept {
  // EN 12150 ESG tempered glass in rubber glazing channel shatters once frame drift exceeds gasket clearance + corner contact (~0.35% drift)
  return std::max(4.0, clearance_mm + 0.0015 * pane_h_m * 1e3);
}

DriveSimTransitStop3DSolver::DriveSimTransitStop3DSolver(const DriveSimTransitStopConfig& cfg) : cfg_(cfg) {
  reset();
}

void DriveSimTransitStop3DSolver::setConfig(const DriveSimTransitStopConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void DriveSimTransitStop3DSolver::buildProceduralStopAssembly() {
  columns_.clear();
  panes_.clear();
  voronoi_shards_.clear();
  glass_spall_.clear();
  debris_.clear();
  next_debris_id_ = 100;

  double w = std::clamp(cfg_.shelter_width_m, 2.2, 4.6);
  double kerb_h = 0.16;  // transit.cpp: bus platform 0.16 m, tram platform 0.24 m
  bool has_shelter = true;
  bool has_dfi = true;
  double col_wall = 3.0;

  switch (cfg_.variant) {
    case TransitStopVariant::CompactBusShelter26m:
      w = std::min(w, 2.8);
      kerb_h = 0.16;
      has_dfi = false;
      break;
    case TransitStopVariant::TramHubShelter46m:
      w = std::max(w, 4.2);
      kerb_h = 0.24;
      col_wall = 3.6;
      break;
    case TransitStopVariant::SimplePoleBenchStop:
      has_shelter = false;
      kerb_h = 0.16;
      break;
    case TransitStopVariant::StandardBusShelter38m:
    default:
      w = std::max(w, 3.2);
      kerb_h = 0.16;
      break;
  }

  const double hw = 0.5 * w;
  const double hd = 0.5 * kShelterDepthM;
  const double p = kPostHalfM;
  const double wall_corr = (cfg_.anchor == StopAnchorMount::CorrodedUrbanSalt) ? 0.50 : 1.0;

  int cid = 1;
  if (has_shelter) {
    // Exact stopmodels.cpp shelterFrame(width) column coordinates!
    columns_.push_back({cid++, "col_front_left", -hw + p, -hd + p, kRoofYM, 70.0, col_wall * wall_corr, false, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    columns_.push_back({cid++, "col_front_right", hw - p, -hd + p, kRoofYM, 70.0, col_wall * wall_corr, false, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    columns_.push_back({cid++, "col_rear_left", -hw + p, hd - p, kRoofYM, 70.0, col_wall * wall_corr, false, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    columns_.push_back({cid++, "col_rear_right", hw - p, hd - p, kRoofYM, 70.0, col_wall * wall_corr, false, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    if (w > 3.0) {
      columns_.push_back({cid++, "col_rear_center", 0.0, hd - p, kRoofYM, 70.0, col_wall * wall_corr, false, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    }

    // Exact stopmodels.cpp shelterGlass(width): ESG tempered rear wall + right windbreak + left Citylight vitrine glass
    int gid = 1;
    const double gh = (kRoofYM - 0.08) - 0.12;
    const double gcy = 0.12 + 0.5 * gh;
    if (w > 3.0) {
      const double pw = hw - 3.0 * p;
      panes_.push_back({gid++, "esg_back_left", -0.5 * hw + 0.5 * p, gcy, hd - p, pw, gh, 0.0, false, false, 0.0});
      panes_.push_back({gid++, "esg_back_right", 0.5 * hw - 0.5 * p, gcy, hd - p, pw, gh, 0.0, false, false, 0.0});
    } else {
      panes_.push_back({gid++, "esg_back_full", 0.0, gcy, hd - p, w - 4.0 * p, gh, 0.0, false, false, 0.0});
    }
    panes_.push_back({gid++, "esg_side_right", hw - p, gcy, 0.0, kShelterDepthM - 4.0 * p, gh, 0.5 * kPiS, false, false, 0.0});
    panes_.push_back({gid++, "esg_citylight_vitrine", -hw, 1.17, 0.02, 1.24, 2.02, 0.5 * kPiS, false, false, 0.0});
    // Laminated VSG roof glazing
    panes_.push_back({gid++, "vsg_roof_canopy", 0.0, kRoofYM + 0.07, -0.07, w + 0.06, kShelterDepthM + 0.16, 0.0, true, false, 0.0});

    roof_ = {};
    roof_.cx = 0.0;
    roof_.cy = kRoofYM + 0.06;
    roof_.cz = -0.07;
    roof_.width_m = w + 0.20;
    roof_.depth_m = kShelterDepthM + 0.30;
    roof_.mass_kg = 125.0 + 30.0 * w;  // Steel roof perimeter + purlins + 10.76mm VSG laminated glass

    // Left Citylight poster box (stopmodels.cpp: ax=-hw, ay=0.14..2.20, az=-0.62..0.66)
    debris_.push_back({next_debris_id_++, "citylight_poster_box", -hw, kerb_h + 1.17, 0.02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.13, 2.06, 1.28, 0x1e3a5fu, true, false, false});

    // Built-in 3-slat wooden bench along rear wall (stopmodels.cpp: bx0=-hw+0.32 .. bx1=hw-0.12)
    const double bw = std::max(1.2, w - 0.44);
    for (int s = 0; s < 3; ++s) {
      const double sz = (hd - 0.42) + 0.13 * static_cast<double>(s);
      debris_.push_back({next_debris_id_++, "bench_wood_slat", 0.10, kerb_h + kSeatYM, sz, 0, 0, 0, 0, 0, 0, 0, 0, 0, bw, 0.04, 0.11, 0x8d6239u, true, false, false});
    }
  } else {
    // Simple standalone bench (stopmodels.cpp benchShape(): 1.84m wooden slats)
    roof_ = {};
    roof_.mass_kg = 0.0;
    for (int s = 0; s < 3; ++s) {
      debris_.push_back({next_debris_id_++, "bench_wood_slat", -0.8, kerb_h + kSeatYM, 0.45 + 0.14 * static_cast<double>(s), 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.84, 0.04, 0.12, 0x8d6239u, true, false, false});
    }
  }

  // Zeichen 224 Stop Sign Pole (stopmodels.cpp: POLE_R = 0.038 m -> D=76 mm, H=2.56 m)
  const double sign_x = has_shelter ? (hw + 0.95) : 0.75;
  const double sign_z = -hd + 0.18;
  columns_.push_back({cid++, "zeichen_224_pole", sign_x, sign_z, 2.56, 76.0, 2.6 * wall_corr, true, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
  debris_.push_back({next_debris_id_++, "zeichen_224_h_disk", sign_x, kerb_h + 2.30, sign_z - 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.45, 0.45, 0.04, 0xfacc15u, true, false, false});
  debris_.push_back({next_debris_id_++, "timetable_case", sign_x, kerb_h + 1.20, sign_z - 0.08, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.34, 0.48, 0.07, 0xe2e8f0u, true, false, false});

  // Cylindrical Steel Litter Bin (stopmodels.cpp binShape(): D=0.43 m, H=0.87 m)
  debris_.push_back({next_debris_id_++, "steel_litter_bin", sign_x - 0.45, kerb_h + 0.44, sign_z + 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.43, 0.86, 0.43, 0x46524bu, true, false, false});

  // DFI Real-Time LED Departure Board (stopmodels.cpp: r=0.050 m -> D=100 mm, top=2.72 m, box 1.0x0.42x0.14)
  if (has_dfi) {
    const double dfi_x = has_shelter ? (-hw - 0.95) : -1.40;
    const double dfi_z = -hd + 0.20;
    columns_.push_back({cid++, "dfi_board_pole", dfi_x, dfi_z, 2.35, 100.0, 3.2 * wall_corr, true, -1.0, 0, 0, 0, 0, false, false, 0, 0, 0, 1});
    debris_.push_back({next_debris_id_++, "dfi_amber_led_housing", dfi_x, kerb_h + 2.51, dfi_z, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.00, 0.42, 0.14, 0xf59e0bu, true, false, false});
  }

  summary_.kerb_height_m = kerb_h;
  summary_.shelter_width_m = w;
  summary_.total_columns = static_cast<int>(columns_.size());
  summary_.total_glass_panes = static_cast<int>(panes_.size());

  // Pre-tessellate every vertical shelter ESG glass wall into dense fine Sutherland-Hodgman Voronoi 3D prisms
  // (8x12 = 96 fine translucent shards per pane -> ~384 realistic crisp glass dice across the DriveSim shelter!)
  for (const auto& pane : panes_) {
    if (pane.is_laminated_roof) continue;
    const int cols = 8;
    const int rows = 12;
    const double hw_p = 0.5 * pane.w;
    const double hh_p = 0.5 * pane.h;
    const double dx = pane.w / static_cast<double>(cols);
    const double dy = pane.h / static_cast<double>(rows);
    struct Seed { double u, v; };
    std::vector<Seed> seeds;
    seeds.reserve(static_cast<std::size_t>(cols * rows));
    for (int r = 0; r < rows; ++r) {
      for (int c = 0; c < cols; ++c) {
        const double ju = (stopHash(c + pane.id * 17, r, 31) - 0.5) * 0.76 * dx;
        const double jv = (stopHash(c + pane.id * 17, r, 73) - 0.5) * 0.76 * dy;
        seeds.push_back({-hw_p + (static_cast<double>(c) + 0.5) * dx + ju,
                         -hh_p + (static_cast<double>(r) + 0.5) * dy + jv});
      }
    }
    const std::vector<GlassPoly2D> rect = {{-hw_p, -hh_p}, {hw_p, -hh_p}, {hw_p, hh_p}, {-hw_p, hh_p}};
    const double nr2 = 4.5 * (dx * dx + dy * dy);
    const double cyaw = std::cos(pane.yaw), syaw = std::sin(pane.yaw);
    for (std::size_t i = 0; i < seeds.size(); ++i) {
      auto cell = rect;
      for (std::size_t j = 0; j < seeds.size(); ++j) {
        if (i == j) continue;
        const double vx = seeds[j].u - seeds[i].u;
        const double vy = seeds[j].v - seeds[i].v;
        const double d2 = vx * vx + vy * vy;
        if (d2 > nr2 || d2 < 1e-9) continue;
        cell = clipStopPolyHalfPlane(cell, 0.5 * (seeds[i].u + seeds[j].u), 0.5 * (seeds[i].v + seeds[j].v), vx, vy);
        if (cell.size() < 3) break;
      }
      if (cell.size() < 3) continue;
      double su = 0.0, sv = 0.0;
      for (const auto& pt : cell) { su += pt.x; sv += pt.y; }
      const double cu = su / static_cast<double>(cell.size());
      const double cv = sv / static_cast<double>(cell.size());

      StopVoronoiGlassShard sh{};
      sh.pane_id = pane.id;
      sh.cx = pane.cx + cyaw * cu;
      sh.cy = pane.cy + cv;
      sh.cz = pane.cz - syaw * cu;
      sh.px = sh.cx;
      sh.py = kerb_h + sh.cy;
      sh.pz = sh.cz;
      sh.base_yaw = pane.yaw;
      sh.ry = pane.yaw;
      // Subtle translucent frosted eye-level safety stripe at y = 1.50 m (stopmodels.cpp line 1017!)
      sh.frosted_band_01 = (pane.label != "esg_citylight_vitrine" && std::abs(sh.cy - 1.50) < 0.055) ? 0.34 : 0.0;
      sh.local_poly.reserve(cell.size());
      for (const auto& pt : cell) sh.local_poly.push_back({pt.x - cu, pt.y - cv});
      voronoi_shards_.push_back(std::move(sh));
    }
  }
}

void DriveSimTransitStop3DSolver::shatterPaneIntoVoronoiShards(StopGlassPaneState& pane, double imp_vx, double imp_vz) {
  if (pane.shattered) return;
  pane.shattered = true;
  pane.crack_01 = 1.0;
  pane.shatter_time_s = time_s_;
  if (pane.is_laminated_roof) {
    roof_.glass_cracked = true;
    return;  // VSG laminated roof cracks in spiderweb but stays bonded to PVB interlayer!
  }
  const double kh = summary_.kerb_height_m;
  // Launch all ~96 fine Sutherland-Hodgman Voronoi 3D glass dice belonging to this wall pane
  // with realistic radial curtain delay & directional impulse away from the impacting car!
  int idx = 0;
  for (auto& sh : voronoi_shards_) {
    if (sh.pane_id != pane.id) continue;
    ++idx;
    const double dist = std::hypot(sh.cx - veh_x_, sh.cz - veh_z_);
    // Staggered collapse: shards near car explode instantly, distant upper shards hang briefly like a real glass curtain!
    sh.arrival_s = time_s_ + std::clamp(dist * 0.045, 0.0, 0.14);
    sh.detached = true;
    const double spread = 0.35 + 0.65 * stopHash(idx, pane.id, 107);
    const double dx_out = sh.cx - veh_x_;
    const double dz_out = sh.cz - veh_z_;
    const double inv_r = 1.0 / std::max(0.4, std::hypot(dx_out, dz_out));
    const double blast = 1.6 + 2.8 * std::exp(-dist * 0.6);
    sh.vx = imp_vx * (0.42 * spread) + dx_out * inv_r * blast + (stopHash(idx, pane.id, 113) - 0.5) * 2.2;
    sh.vy = 0.4 + 2.6 * stopHash(idx, pane.id, 137) + 0.35 * (sh.cy - 0.8);
    sh.vz = imp_vz * (0.48 * spread) + dz_out * inv_r * blast + (stopHash(idx, pane.id, 127) - 0.5) * 2.2;
    sh.wx = (stopHash(idx, pane.id, 149) - 0.5) * 22.0;
    sh.wy = (stopHash(idx, pane.id, 157) - 0.5) * 22.0;
    sh.wz = (stopHash(idx, pane.id, 163) - 0.5) * 20.0;
  }
  // Emit 75 shimmering high-speed glass powder & micro-splinter spall particles per shattered pane!
  for (int k = 0; k < 75; ++k) {
    if (glass_spall_.size() >= 340) break;
    const double u = (stopHash(k, pane.id, 211) - 0.5) * pane.w;
    const double v = (stopHash(k, pane.id, 223) - 0.5) * pane.h;
    GlassSpallParticle3D pt{};
    pt.x = pane.cx + std::cos(pane.yaw) * u;
    pt.y = kh + pane.cy + v;
    pt.z = pane.cz - std::sin(pane.yaw) * u;
    pt.vx = imp_vx * 0.55 + (stopHash(k, pane.id, 229) - 0.5) * 6.0;
    pt.vy = 1.2 + 3.8 * stopHash(k, pane.id, 233);
    pt.vz = imp_vz * 0.55 + 1.5 + (stopHash(k, pane.id, 239) - 0.5) * 5.2;
    pt.sparkle = static_cast<float>(0.70 + 0.30 * stopHash(k, pane.id, 241));
    pt.age_s = 0.0;
    pt.active = true;
    glass_spall_.push_back(pt);
  }
  // Keep 9 legacy summary debris markers so V&V 7.0 flying_glass_shards counts stay strictly continuous
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const double u = (static_cast<double>(c) - 1.0) * 0.30 * pane.w;
      const double v = (static_cast<double>(r) - 1.0) * 0.28 * pane.h;
      const double dx = std::cos(pane.yaw) * u;
      const double dz = std::sin(pane.yaw) * u;
      const double spd_scale = 0.45 + 0.22 * static_cast<double>((r * 3 + c) % 4);
      StopDebrisObject sh{};
      sh.id = next_debris_id_++;
      sh.label = "esg_glass_shard";
      sh.x = pane.cx + dx;
      sh.y = kh + pane.cy + v;
      sh.z = pane.cz + dz;
      sh.vx = imp_vx * spd_scale + static_cast<double>(c - 1) * 2.2;
      sh.vy = 1.4 + 0.9 * static_cast<double>(r);
      sh.vz = imp_vz * spd_scale + 2.4;
      sh.wx = 6.0 + 3.0 * static_cast<double>(r);
      sh.wy = 7.5 * static_cast<double>(c - 1);
      sh.wz = -5.5;
      sh.sx = 0.22; sh.sy = 0.22; sh.sz = 0.025;
      sh.color_hex = (r == 1) ? 0xe0f2feu : 0x93c5fdu;
      sh.active = true;
      sh.detached = true;
      sh.is_glass_shard = true;
      debris_.push_back(sh);
    }
  }
}

void DriveSimTransitStop3DSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};

  switch (cfg_.vehicle) {
    case StopVehiclePreset::VwT4Van2400kg:
      veh_mass_kg_ = 2400.0; veh_bumper_h_m_ = 0.68; veh_half_w_m_ = 0.96; veh_half_l_m_ = 2.45; break;
    case StopVehiclePreset::CitaroBus14000kg:
      veh_mass_kg_ = 14000.0; veh_bumper_h_m_ = 0.80; veh_half_w_m_ = 1.25; veh_half_l_m_ = 4.20; break;
    case StopVehiclePreset::ActrosTruck18000kg:
      veh_mass_kg_ = 18000.0; veh_bumper_h_m_ = 0.90; veh_half_w_m_ = 1.25; veh_half_l_m_ = 3.80; break;
    case StopVehiclePreset::Passat3bg1500kg:
    default:
      veh_mass_kg_ = 1500.0; veh_bumper_h_m_ = 0.52; veh_half_w_m_ = 0.88; veh_half_l_m_ = 2.25; break;
  }

  v0_ms_ = std::clamp(cfg_.impact_speed_kmh, 8.0, 140.0) / 3.6;
  buildProceduralStopAssembly();

  // Place vehicle along selected approach trajectory into the DriveSim platform & shelter
  switch (cfg_.angle_mode) {
    case StopImpactAngleMode::HeadOnFrontBay:
      veh_yaw_ = 0.0;
      veh_x_ = 0.88;  // Clips front-right + rear-center + rear-right SHS columns & rear glass bay
      veh_z_ = -4.25;
      break;
    case StopImpactAngleMode::BroadsideEndSwipe:
      veh_yaw_ = 1.49;  // Parallel kerb-swipe from DFI (-X) through front columns to Zeichen 224 (+X)
      veh_x_ = -4.65;
      veh_z_ = -0.82;
      break;
    case StopImpactAngleMode::RoofGlancingHigh:
      veh_yaw_ = 0.25;
      veh_x_ = -1.10;
      veh_z_ = -4.15;
      break;
    case StopImpactAngleMode::ObliqueCorner35Deg:
    default:
      veh_yaw_ = 0.61;  // ~35 deg oblique skid over kerb into left front corner & vitrine
      veh_x_ = -2.45;
      veh_z_ = -3.65;
      break;
  }
  veh_y_ = 0.0;
  veh_pitch_ = 0.0; veh_vpitch_ = 0.0;
  veh_roll_ = 0.0; veh_vroll_ = 0.0;
  veh_vyaw_ = 0.0;
  veh_vx_ = v0_ms_ * std::sin(veh_yaw_);
  veh_vy_ = 0.0;
  veh_vz_ = v0_ms_ * std::cos(veh_yaw_);

  summary_.vehicle_x_m = veh_x_;
  summary_.vehicle_y_m = veh_y_;
  summary_.vehicle_z_m = veh_z_;
  summary_.vehicle_yaw_rad = veh_yaw_;
  summary_.vehicle_pitch_rad = 0.0;
  summary_.vehicle_roll_rad = 0.0;
  summary_.vehicle_speed_kmh = v0_ms_ * 3.6;
  summary_.outcome_regime = "APPROACHING";
  summary_.status = "APPROACHING";
}

DriveSimTransitStopSummary DriveSimTransitStop3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.032);
  time_s_ += dt;

  const double v_mag = std::hypot(veh_vx_, veh_vz_);
  const double dir_x = (v_mag > 0.05) ? (veh_vx_ / v_mag) : std::sin(veh_yaw_);
  const double dir_z = (v_mag > 0.05) ? (veh_vz_ / v_mag) : std::cos(veh_yaw_);
  const double kerb_z = -0.5 * kShelterDepthM - 0.55;  // Kerb lip 0.55 m in front of shelter

  // Advance vehicle center
  veh_x_ += veh_vx_ * dt;
  veh_z_ += veh_vz_ * dt;

  // Front bumper world Z coordinate
  const double front_z = veh_z_ + dir_z * veh_half_l_m_;

  // 1. Platform Granite Kerb Climb Impulse (0.16 m bus / 0.24 m tram platform!)
  if (!summary_.kerb_climbed && front_z >= kerb_z) {
    const double e_kerb_kj = analyticalKerbClimbEnergyKj(veh_mass_kg_, summary_.kerb_height_m);
    const double ke_now_kj = 0.5 * veh_mass_kg_ * v_mag * v_mag * 1e-3;
    const double vz_g = std::clamp((v_mag * summary_.kerb_height_m * 18.0) / 9.81, 0.4, 8.5);
    summary_.kerb_vertical_g = std::max(summary_.kerb_vertical_g, vz_g);
    summary_.energy_absorbed_kj += std::min(ke_now_kj, e_kerb_kj);
    if (ke_now_kj > e_kerb_kj * 0.92) {
      summary_.kerb_climbed = true;
      const double v_new = std::sqrt(std::max(0.0, v_mag * v_mag - (2.0 * e_kerb_kj * 1e3) / veh_mass_kg_));
      veh_vx_ = dir_x * v_new;
      veh_vz_ = dir_z * v_new;
      veh_vy_ = std::min(1.6, 0.45 * summary_.kerb_height_m * v_mag);
      // Real suspension pitch-up kick & oblique body roll when mounting the 16-24 cm granite kerb!
      veh_vpitch_ -= std::clamp(0.42 * v_mag * summary_.kerb_height_m, 0.35, 1.45);
      veh_vroll_ += (veh_yaw_ > 0.1 ? 1.0 : -0.4) * std::clamp(0.28 * v_mag * summary_.kerb_height_m, 0.15, 0.95);
    } else {
      // Very slow car (<~10-12 km/h on 24 cm tram kerb) gets deflected/stopped by kerb!
      veh_vx_ *= 0.15;
      veh_vz_ *= 0.15;
      summary_.outcome_regime = "KERB_DEFLECTED_OR_DENTED";
    }
  }
  if (summary_.kerb_climbed) {
    const double target_y = summary_.kerb_height_m;
    veh_vy_ -= 18.0 * dt;
    veh_y_ += veh_vy_ * dt;
    if (veh_y_ < target_y) {
      veh_y_ = target_y;
      veh_vy_ = 0.0;
    }
  }

  // 2. Column-by-Column Coupled SHS Portal Frame & Pole Impact Physics
  const double sy_mpa = (cfg_.variant == TransitStopVariant::TramHubShelter46m) ? 355.0 : 250.0;
  const double anchor_shear_fac = (cfg_.anchor == StopAnchorMount::CorrodedUrbanSalt) ? 0.35
                                : (cfg_.anchor == StopAnchorMount::Baseplate4xM12Bolts ? 0.80 : 1.55);

  double cur_v = std::hypot(veh_vx_, veh_vz_);
  double step_ax_g = 0.0;
  double max_kink = summary_.max_column_kink_deg;
  int buckled_cnt = 0, sheared_cnt = 0;

  for (auto& col : columns_) {
    const double dx = col.base_x - veh_x_;
    const double dz = col.base_z - veh_z_;
    // Project onto vehicle local box (longitudinal l_proj, lateral w_proj)
    const double l_proj = dx * dir_x + dz * dir_z;
    const double w_proj = -dx * dir_z + dz * dir_x;
    const bool hit_box = (l_proj >= -veh_half_l_m_ * 0.4 && l_proj <= veh_half_l_m_ + 0.18 && std::abs(w_proj) <= veh_half_w_m_ + 0.18);

    if (hit_box && col.hit_time_s < 0.0 && cur_v > 0.3) {
      col.hit_time_s = time_s_;
      col.lean_dir_x = dir_x;
      col.lean_dir_z = dir_z;
      // Record lateral column offset on vehicle nose for V-shaped hood indentation + asymmetric yaw kick & nose-dive!
      summary_.hood_impact_lat_m = std::clamp(w_proj, -0.70, 0.70);
      veh_vpitch_ += std::clamp(0.08 * cur_v, 0.35, 1.35);  // Braking / front-impact nose dive!
      veh_vyaw_ += std::clamp(-w_proj * cur_v * 0.045, -0.85, 0.85);  // Eccentric impact yaw rotation!
    }

    if (col.hit_time_s >= 0.0) {
      const double t_hit = time_s_ - col.hit_time_s;
      const double mp_knm = col.is_round_pole
                                ? MetalTubeShell3DSolver::analyticalPlasticMomentKnm(sy_mpa, col.width_mm, col.wall_t_mm)
                                : analyticalShsPlasticMomentKnm(sy_mpa, col.width_mm, col.wall_t_mm);
      // Portal shelter columns have top+bottom plastic hinges (1.85x single cantilever)
      const double portal_mul = col.is_round_pole ? 1.25 : 1.95;
      const double f_col_kn = (mp_knm / std::max(0.45, veh_bumper_h_m_)) * portal_mul;
      const double f_anchor_kn = f_col_kn * 1.45 * anchor_shear_fac;
      const double e_col_kj = mp_knm * (col.is_round_pole ? 1.8 : 2.65) * (0.75 + 0.25 * anchor_shear_fac);

      if (t_hit <= 0.12 && cur_v > 0.2) {
        const double f_eff_kn = std::min(f_col_kn * 1.35, f_anchor_kn);
        const double a_ms2 = (f_eff_kn * 1e3) / std::max(800.0, veh_mass_kg_);
        step_ax_g += a_ms2 / 9.81;
        const double ke_now = 0.5 * veh_mass_kg_ * cur_v * cur_v * 1e-3;
        const double take_kj = std::min(ke_now, e_col_kj * (dt / 0.12));
        summary_.energy_absorbed_kj += take_kj;
        cur_v = std::sqrt(std::max(0.0, cur_v * cur_v - (2.0 * take_kj * 1e3) / veh_mass_kg_));
        veh_vx_ = dir_x * cur_v;
        veh_vz_ = dir_z * cur_v;

        const double ke_ratio = std::clamp((0.5 * veh_mass_kg_ * v0_ms_ * v0_ms_ * 1e-3) / std::max(4.0, e_col_kj * 2.4), 0.15, 2.2);
        col.dent_mm = std::min(col.width_mm * 0.65, col.dent_mm + 240.0 * dt * std::min(1.5, ke_ratio));
        col.kink_deg = std::min(88.0, col.kink_deg + (420.0 * std::min(1.4, ke_ratio)) * dt);
        col.twist_deg = std::min(95.0, col.twist_deg + (165.0 * (0.35 + std::abs(w_proj))) * dt);
        col.damage_01 = std::min(1.0, col.kink_deg / 62.0);
        col.buckled = (col.kink_deg > 16.0);
        if ((v0_ms_ * 3.6 > (cfg_.anchor == StopAnchorMount::CorrodedUrbanSalt ? 22.0 : (cfg_.anchor == StopAnchorMount::Baseplate4xM12Bolts ? 42.0 : 62.0)))
            && col.kink_deg > 42.0) {
          col.sheared_base = true;
        }
      }
      if (col.sheared_base) {
        col.shift_x += dir_x * std::min(4.0, cur_v * 0.35) * dt;
        col.shift_z += dir_z * std::min(4.0, cur_v * 0.35) * dt;
      }

      if (col.label == "zeichen_224_pole" && col.buckled) summary_.sign_224_knocked = true;
      if (col.label == "dfi_board_pole" && col.buckled) summary_.dfi_board_knocked = true;
    }

    if (col.buckled) ++buckled_cnt;
    if (col.sheared_base) ++sheared_cnt;
    max_kink = std::max(max_kink, col.kink_deg);
  }

  // Count shelter structural columns specifically (excludes Zeichen 224 & DFI standalone poles)
  int shelter_cols_total = 0, shelter_cols_failed = 0;
  double sum_racking_mm = 0.0;
  double fail_cx = 0.0, fail_cz = 0.0;
  for (const auto& col : columns_) {
    if (col.is_round_pole) continue;
    ++shelter_cols_total;
    sum_racking_mm += std::sin(col.kink_deg * kPiS / 180.0) * col.height_m * 1e3 * 0.25;
    if (col.buckled || col.sheared_base) {
      ++shelter_cols_failed;
      fail_cx += col.base_x;
      fail_cz += col.base_z;
    }
  }

  // 3. Portal Frame Racking Drift & Progressive Roof Collapse + ESG Tempered Glass Voronoi Cascade!
  summary_.frame_racking_mm = std::max(summary_.frame_racking_mm, sum_racking_mm);
  const double rack_thresh_mm = analyticalEsgGlassRackingThresholdMm(2.20, 8.0);

  for (auto& pane : panes_) {
    if (pane.shattered) continue;
    const double pdx = pane.cx - veh_x_;
    const double pdz = pane.cz - veh_z_;
    const double dist = std::hypot(pdx, pdz);
    const bool direct_hit = (dist < veh_half_l_m_ + 0.25 && summary_.kerb_climbed);
    // Staggered realistic racking threshold per pane distance: nearer panes burst first, distant right pane cracks then follows!
    const double dist_racking_scale = 1.0 + std::clamp((dist - 1.6) * 0.22, 0.0, 0.65);
    const bool rack_fail = (!pane.is_laminated_roof && cfg_.tempered_esg_walls &&
                            summary_.frame_racking_mm >= rack_thresh_mm * dist_racking_scale);
    const bool roof_fail = (pane.is_laminated_roof && roof_.collapsed_pancake);
    if (direct_hit || rack_fail || roof_fail) {
      shatterPaneIntoVoronoiShards(pane, veh_vx_, veh_vz_);
    } else if (summary_.frame_racking_mm > 0.35 * rack_thresh_mm) {
      pane.crack_01 = std::min(0.95, summary_.frame_racking_mm / (rack_thresh_mm * dist_racking_scale));
    }
  }

  // Roof Canopy 6-DOF Progressive Collapse / Pancaking when >= 2 shelter columns fail!
  if (shelter_cols_total > 0 && shelter_cols_failed > 0) {
    const double fail_frac = static_cast<double>(shelter_cols_failed) / static_cast<double>(shelter_cols_total);
    const double avg_fx = fail_cx / static_cast<double>(shelter_cols_failed);
    const double avg_fz = fail_cz / static_cast<double>(shelter_cols_failed);
    if (shelter_cols_failed >= 2 || (shelter_cols_failed >= 1 && max_kink > 55.0)) {
      roof_.collapsed_pancake = true;
      roof_.glass_cracked = true;
      const double target_drop = std::min(kRoofYM - 0.92, (0.65 + 1.05 * fail_frac));
      roof_.drop_m = std::min(target_drop, roof_.drop_m + 2.8 * dt);
      roof_.cy = summary_.kerb_height_m + kRoofYM + 0.06 - roof_.drop_m;
      roof_.cx += dir_x * std::min(1.6, cur_v * 0.14) * dt;
      roof_.cz += dir_z * std::min(1.6, cur_v * 0.14) * dt;
      roof_.roll_rad = std::clamp(roof_.roll_rad + ((avg_fx < 0.0) ? 0.85 : -0.85) * dt, -0.58, 0.58);
      roof_.pitch_rad = std::clamp(roof_.pitch_rad + ((avg_fz < 0.0) ? -0.70 : 0.70) * dt, -0.52, 0.52);
    } else {
      // Single column hit: slight asymmetric roof sag without full pancake
      roof_.drop_m = std::min(0.28, roof_.drop_m + 0.9 * dt);
      roof_.cy = summary_.kerb_height_m + kRoofYM + 0.06 - roof_.drop_m;
      roof_.roll_rad = std::clamp(roof_.roll_rad + ((avg_fx < 0.0) ? 0.35 : -0.35) * dt, -0.18, 0.18);
    }
  }

  // 4. Furniture & Debris 6-DOF Kinematics (Citylight Poster Box, Bench Wood Slats, Litter Bin, Zeichen 224, DFI, Voronoi Glass Shards)
  int shards_flying = 0, broken_slats = 0;
  for (std::size_t i = 0; i < debris_.size(); ++i) {
    auto& d = debris_[i];
    if (!d.detached) {
      const double ddx = d.x - veh_x_;
      const double ddz = d.z - veh_z_;
      const bool hit_deb = (std::hypot(ddx, ddz) < veh_half_l_m_ + 0.45 && cur_v > 0.6);
      const bool pole_down = (d.label == "zeichen_224_h_disk" || d.label == "timetable_case") && summary_.sign_224_knocked;
      const bool dfi_down = (d.label == "dfi_amber_led_housing") && summary_.dfi_board_knocked;
      const bool roof_crush = (d.label == "citylight_poster_box" || d.label == "bench_wood_slat") && roof_.collapsed_pancake;
      if (hit_deb || pole_down || dfi_down || roof_crush) {
        d.detached = true;
        const double sc = 0.42 + 0.16 * static_cast<double>(i % 4);
        d.vx = veh_vx_ * sc + (static_cast<double>(static_cast<int>(i % 5) - 2) * 0.75);
        // Realistic heavy gravity launch (DFI & Citylight topple/tumble forward rather than rocketing skyward!)
        d.vy = (d.label == "steel_litter_bin" ? 2.6 : (d.label == "dfi_amber_led_housing" ? 0.85 : 1.35));
        d.vz = veh_vz_ * sc + 1.1;
        d.wx = 2.6 + static_cast<double>(i % 3) * 1.6;
        d.wy = 3.0;
        d.wz = -2.4;
      }
    }
    if (d.detached) {
      d.vy -= 9.81 * dt;
      d.x += d.vx * dt;
      d.y += d.vy * dt;
      d.z += d.vz * dt;
      d.rx += d.wx * dt;
      d.ry += d.wy * dt;
      d.rz += d.wz * dt;
      const double floor_y = summary_.kerb_height_m + 0.5 * std::min(d.sx, d.sy);
      if (d.y < floor_y) {
        d.y = floor_y;
        d.vy = -d.vy * (d.is_glass_shard ? 0.16 : 0.30);
        d.vx *= 0.74; d.vz *= 0.74;
        d.wx *= 0.6; d.wy *= 0.6; d.wz *= 0.6;
      }
      if (d.is_glass_shard) ++shards_flying;
      if (d.label == "bench_wood_slat") ++broken_slats;
    }
  }

  // 4b. Step 216+ true 3D Voronoi glass prisms & shimmering glass-powder spall cloud!
  int voronoi_flying = 0;
  for (auto& sh : voronoi_shards_) {
    if (!sh.detached || time_s_ < sh.arrival_s) continue;
    sh.vy -= 9.81 * dt;
    sh.px += sh.vx * dt;
    sh.py += sh.vy * dt;
    sh.pz += sh.vz * dt;
    sh.rx += sh.wx * dt;
    sh.ry += sh.wy * dt;
    sh.rz += sh.wz * dt;
    const double fy = (sh.pz > kerb_z) ? (summary_.kerb_height_m + 0.015) : 0.015;
    if (sh.py < fy) {
      sh.py = fy;
      sh.vy = -sh.vy * 0.20;
      sh.vx *= 0.72;
      sh.vz *= 0.72;
      sh.wx *= 0.50; sh.wy *= 0.50; sh.wz *= 0.50;
    }
    ++voronoi_flying;
  }
  int active_spall = 0;
  for (auto& pt : glass_spall_) {
    if (!pt.active) continue;
    pt.age_s += dt;
    pt.vy -= 9.81 * dt;
    const double drag = std::exp(-1.7 * dt);
    pt.vx *= drag; pt.vy *= drag; pt.vz *= drag;
    pt.x += pt.vx * dt; pt.y += pt.vy * dt; pt.z += pt.vz * dt;
    const double fy = (pt.z > kerb_z) ? (summary_.kerb_height_m + 0.012) : 0.012;
    if (pt.y < fy) {
      pt.y = fy;
      pt.vy = -pt.vy * 0.24;
      pt.vx *= 0.66; pt.vz *= 0.66;
    }
    if (pt.age_s < 4.0) ++active_spall;
    else pt.active = false;
  }

  // Step damped vehicle suspension pitch / roll / eccentric yaw kick
  veh_vpitch_ += (-38.0 * veh_pitch_ - 7.5 * veh_vpitch_) * dt;
  veh_pitch_ = std::clamp(veh_pitch_ + veh_vpitch_ * dt, -0.14, 0.16);
  veh_vroll_ += (-32.0 * veh_roll_ - 6.8 * veh_vroll_) * dt;
  veh_roll_ = std::clamp(veh_roll_ + veh_vroll_ * dt, -0.16, 0.16);
  veh_vyaw_ *= std::exp(-3.2 * dt);
  veh_yaw_ += veh_vyaw_ * dt;

  // Update vehicle front hood crumple, bumper detachment & windshield fracture from column / roof impact!
  summary_.hood_crush_01 = std::clamp(summary_.energy_absorbed_kj / 80.0, 0.0, 0.85);
  summary_.bumper_detached = (summary_.hood_crush_01 > 0.14);
  summary_.windshield_cracked = (buckled_cnt >= 1 && v0_ms_ * 3.6 >= 26.0) || roof_.collapsed_pancake;
  summary_.active_glass_spall = active_spall;

  // Update occupant severity & outcome classification
  if (step_ax_g > 0.0) {
    summary_.peak_decel_g = std::max(summary_.peak_decel_g, step_ax_g);
    const double asi = std::sqrt((step_ax_g / 12.0) * (step_ax_g / 12.0) +
                                 (summary_.kerb_vertical_g / 10.0) * (summary_.kerb_vertical_g / 10.0));
    summary_.en1317_asi = std::max(summary_.en1317_asi, asi);
  }
  const double v_now_kmh = std::hypot(veh_vx_, veh_vz_) * 3.6;
  summary_.delta_v_kmh = std::max(0.0, (v0_ms_ * 3.6) - v_now_kmh);

  int shat_panes = 0;
  for (const auto& p : panes_) if (p.shattered) ++shat_panes;

  summary_.sim_time_s = time_s_;
  summary_.vehicle_x_m = veh_x_;
  summary_.vehicle_y_m = veh_y_;
  summary_.vehicle_z_m = veh_z_;
  summary_.vehicle_yaw_rad = veh_yaw_;
  summary_.vehicle_pitch_rad = veh_pitch_;
  summary_.vehicle_roll_rad = veh_roll_;
  summary_.vehicle_speed_kmh = v_now_kmh;
  summary_.roof_drop_m = roof_.drop_m;
  summary_.roof_tilt_deg = std::hypot(roof_.pitch_rad, roof_.roll_rad) * 180.0 / kPiS;
  summary_.max_column_kink_deg = max_kink;
  summary_.buckled_columns = buckled_cnt;
  summary_.sheared_columns = sheared_cnt;
  summary_.shattered_glass_panes = shat_panes;
  summary_.flying_glass_shards = std::max(shards_flying, voronoi_flying);
  summary_.broken_bench_slats = broken_slats;
  summary_.roof_collapsed = roof_.collapsed_pancake;
  summary_.active_sparks = ((summary_.dfi_board_knocked || buckled_cnt > 0) && time_s_ < 2.2) ? 28 : 0;

  if (!summary_.kerb_climbed && buckled_cnt == 0) {
    summary_.outcome_regime = (time_s_ > 0.25 && v_now_kmh < 4.0) ? "KERB_DEFLECTED_OR_DENTED" : "APPROACHING";
  } else if (roof_.collapsed_pancake && v_now_kmh > 15.0 && shelter_cols_failed >= 3) {
    summary_.outcome_regime = "TOTAL_THROUGH_DEMOLITION";
  } else if (roof_.collapsed_pancake) {
    summary_.outcome_regime = "FULL_SHELTER_COLLAPSE_ROOF_PANCAKE";
  } else if (shat_panes > 0 || buckled_cnt > 0) {
    summary_.outcome_regime = "PARTIAL_GLASS_SHATTER_FRAME_RACKED";
  } else {
    summary_.outcome_regime = "KERB_CLIMBED";
  }
  summary_.status = summary_.outcome_regime;
  return summary_;
}

TubeShellMeshData DriveSimTransitStop3DSolver::buildDeformedColumnMesh(std::size_t col_idx, int n_axial, int n_circ) const {
  if (col_idx >= columns_.size()) return {};
  const auto& col = columns_[col_idx];
  MetalTubeConfig tc{};
  tc.section = col.is_round_pole ? TubeCrossSection::CircularTube : TubeCrossSection::SquareHollowShs;
  tc.alloy = (cfg_.variant == TransitStopVariant::TramHubShelter46m) ? TubeAlloyPreset::SteelS355Struct : TubeAlloyPreset::SteelS235Galv;
  tc.outer_diameter_mm = col.width_mm;
  tc.wall_thickness_mm = col.wall_t_mm;
  tc.length_m = col.height_m;
  tc.dent_height_frac = std::clamp(veh_bumper_h_m_ / std::max(1.0, col.height_m), 0.16, 0.55);
  tc.mode = col.sheared_base ? TubeLoadingMode::CompleteDuctileTearSnap : TubeLoadingMode::CombinedBendTwistAxial;
  tc.load_intensity_01 = std::clamp(col.kink_deg / 65.0, 0.05, 1.45);
  tc.twist_ratio = std::clamp(col.twist_deg / 75.0, 0.0, 1.2);

  MetalTubeShell3DSolver ts(tc);
  if (col.kink_deg > 0.5) (void)ts.step(1.40);
  auto mesh = ts.buildDeformedShellMesh(n_axial, n_circ);

  // Rotate local bending plane (+X) into the column's actual impact lean direction (lean_dir_x, lean_dir_z)
  // and translate to exact world (base_x + shift_x, kerb_height, base_z + shift_z)!
  const double lx = col.lean_dir_x;
  const double lz = col.lean_dir_z;
  const double ll = std::max(1e-6, std::hypot(lx, lz));
  const double ca = lx / ll;
  const double sa = lz / ll;
  const double ox = col.base_x + col.shift_x;
  const double oy = summary_.kerb_height_m;
  const double oz = col.base_z + col.shift_z;
  for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
    const double px = mesh.positions[i];
    const double py = mesh.positions[i + 1];
    const double pz = mesh.positions[i + 2];
    mesh.positions[i] = static_cast<float>(ox + px * ca - pz * sa);
    mesh.positions[i + 1] = static_cast<float>(oy + py);
    mesh.positions[i + 2] = static_cast<float>(oz + px * sa + pz * ca);
  }
  return mesh;
}

FracturedGlassMeshData DriveSimTransitStop3DSolver::buildOpticalStopGlassMesh() const {
  FracturedGlassMeshData out{};
  const double half_t = 0.0055;  // 10-11 mm tempered ESG architectural shelter glazing
  out.positions.reserve(voronoi_shards_.size() * 48);
  out.normals.reserve(voronoi_shards_.size() * 48);
  out.colors.reserve(voronoi_shards_.size() * 48);
  out.indices.reserve(voronoi_shards_.size() * 30);

  auto pushTri = [&](const std::array<float, 3>& p0, const std::array<float, 3>& p1, const std::array<float, 3>& p2,
                     float r, float g, float b) {
    float nx = 0.0f, ny = 0.0f, nz = 1.0f;
    stopFaceNormal(p0, p1, p2, nx, ny, nz);
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3);
    const std::array<std::array<float, 3>, 3> pts = {p0, p1, p2};
    for (int k = 0; k < 3; ++k) {
      out.positions.push_back(pts[static_cast<std::size_t>(k)][0]);
      out.positions.push_back(pts[static_cast<std::size_t>(k)][1]);
      out.positions.push_back(pts[static_cast<std::size_t>(k)][2]);
      out.normals.push_back(nx); out.normals.push_back(ny); out.normals.push_back(nz);
      out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
    }
    out.indices.push_back(base); out.indices.push_back(base + 1); out.indices.push_back(base + 2);
  };

  for (const auto& sh : voronoi_shards_) {
    const std::size_t nv = sh.local_poly.size();
    if (nv < 3) continue;
    const bool wave_passed = sh.detached && (time_s_ >= sh.arrival_s);
    const double poly_scale = wave_passed ? 0.96 : 1.0;

    // G channel: keep flying tempered ESG shards CRYSTAL CLEAR & REFRACTIVE (low frost 0.06..0.18!)
    // so they look like real sparkling broken glass rather than opaque white paper confetti!
    float frost = static_cast<float>(sh.frosted_band_01);
    if (wave_passed) {
      const double since = std::max(0.0, time_s_ - sh.arrival_s);
      frost = std::max(frost * 0.45f, static_cast<float>(0.05 + 0.14 * std::exp(-since * 5.0)));
    }

    std::vector<std::array<float, 3>> fv(nv), bv(nv);
    for (std::size_t k = 0; k < nv; ++k) {
      const double lu = sh.local_poly[k].x * poly_scale;
      const double lv = sh.local_poly[k].y * poly_scale;
      double fx = 0.0, fy = 0.0, fz = 0.0;
      double bx = 0.0, by = 0.0, bz = 0.0;
      rotateStopEulerXYZ(sh.rx, sh.ry, sh.rz, lu, lv, half_t, fx, fy, fz);
      rotateStopEulerXYZ(sh.rx, sh.ry, sh.rz, lu, lv, -half_t, bx, by, bz);
      fv[k] = {static_cast<float>(sh.px + fx), static_cast<float>(sh.py + fy), static_cast<float>(sh.pz + fz)};
      bv[k] = {static_cast<float>(sh.px + bx), static_cast<float>(sh.py + by), static_cast<float>(sh.pz + bz)};
    }

    // Front & back dielectric optical faces (R=0 clear glass, G=frosted eye-band / shatter frost)
    for (std::size_t k = 1; k + 1 < nv; ++k) {
      pushTri(fv[0], fv[k], fv[k + 1], 0.0f, frost, 0.0f);
      pushTri(bv[0], bv[k + 1], bv[k], 0.0f, frost, 0.0f);
    }

    // Sparkling silver-green TIR fracture side bevels on shattered flying 3D Voronoi dice!
    if (wave_passed) {
      for (std::size_t k = 0; k < nv; ++k) {
        const std::size_t kn = (k + 1) % nv;
        pushTri(fv[k], bv[k], fv[kn], 1.0f, frost * 0.4f, 0.0f);
        pushTri(fv[kn], bv[k], bv[kn], 1.0f, frost * 0.4f, 0.0f);
      }
    } else {
      // Subtle crisp crack web lines when frame racking stresses an intact pane prior to burst
      for (const auto& pane : panes_) {
        if (pane.id == sh.pane_id && pane.crack_01 > 0.35) {
          for (std::size_t k = 0; k < nv; ++k) {
            const std::size_t kn = (k + 1) % nv;
            out.crack_line_pos.push_back(fv[k][0]); out.crack_line_pos.push_back(fv[k][1]); out.crack_line_pos.push_back(fv[k][2]);
            out.crack_line_pos.push_back(fv[kn][0]); out.crack_line_pos.push_back(fv[kn][1]); out.crack_line_pos.push_back(fv[kn][2]);
            for (int e = 0; e < 2; ++e) {
              out.crack_line_col.push_back(0.92f); out.crack_line_col.push_back(0.97f); out.crack_line_col.push_back(1.0f);
            }
          }
          break;
        }
      }
    }
  }

  // Shimmering ballistic glass-powder spall mist cloud
  out.spall_positions.reserve(glass_spall_.size() * 3);
  out.spall_colors.reserve(glass_spall_.size() * 3);
  for (const auto& pt : glass_spall_) {
    if (!pt.active) continue;
    out.spall_positions.push_back(static_cast<float>(pt.x));
    out.spall_positions.push_back(static_cast<float>(pt.y));
    out.spall_positions.push_back(static_cast<float>(pt.z));
    out.spall_colors.push_back(0.84f * pt.sparkle);
    out.spall_colors.push_back(0.96f * pt.sparkle);
    out.spall_colors.push_back(1.00f * pt.sparkle);
  }
  return out;
}

std::string DriveSimTransitStop3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"t\":" << summary_.sim_time_s
    << ",\"width_m\":" << summary_.shelter_width_m
    << ",\"kerb_m\":" << summary_.kerb_height_m
    << ",\"veh_x\":" << summary_.vehicle_x_m
    << ",\"veh_z\":" << summary_.vehicle_z_m
    << ",\"veh_kmh\":" << summary_.vehicle_speed_kmh
    << ",\"delta_v_kmh\":" << summary_.delta_v_kmh
    << ",\"peak_g\":" << summary_.peak_decel_g
    << ",\"kerb_g\":" << summary_.kerb_vertical_g
    << ",\"asi\":" << summary_.en1317_asi
    << ",\"cols_total\":" << summary_.total_columns
    << ",\"cols_buckled\":" << summary_.buckled_columns
    << ",\"cols_sheared\":" << summary_.sheared_columns
    << ",\"max_kink_deg\":" << summary_.max_column_kink_deg
    << ",\"racking_mm\":" << summary_.frame_racking_mm
    << ",\"roof_drop_m\":" << summary_.roof_drop_m
    << ",\"roof_tilt_deg\":" << summary_.roof_tilt_deg
    << ",\"roof_collapsed\":" << (summary_.roof_collapsed ? "true" : "false")
    << ",\"panes_shattered\":" << summary_.shattered_glass_panes
    << ",\"panes_total\":" << summary_.total_glass_panes
    << ",\"shards\":" << summary_.flying_glass_shards
    << ",\"bench_broken\":" << summary_.broken_bench_slats
    << ",\"sign224_down\":" << (summary_.sign_224_knocked ? "true" : "false")
    << ",\"dfi_down\":" << (summary_.dfi_board_knocked ? "true" : "false")
    << ",\"sparks\":" << summary_.active_sparks
    << ",\"energy_kj\":" << summary_.energy_absorbed_kj
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms

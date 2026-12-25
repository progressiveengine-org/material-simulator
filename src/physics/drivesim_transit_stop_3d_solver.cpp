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
    const double spread = 0.28 + 0.42 * stopHash(idx, pane.id, 107);
    const double dx_out = sh.cx - veh_x_;
    const double dz_out = sh.cz - veh_z_;
    const double inv_r = 1.0 / std::max(0.4, std::hypot(dx_out, dz_out));
    const double blast = 1.1 + 1.9 * std::exp(-dist * 0.65);
    sh.vx = imp_vx * (0.34 * spread) + dx_out * inv_r * blast + (stopHash(idx, pane.id, 113) - 0.5) * 1.8;
    sh.vy = 0.35 + 2.0 * stopHash(idx, pane.id, 137) + 0.28 * (sh.cy - 0.8);
    sh.vz = imp_vz * (0.36 * spread) + dz_out * inv_r * blast + (stopHash(idx, pane.id, 127) - 0.5) * 1.8;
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

  // Post-impact wheel-lock, crumpled-undercarriage & entangled-roof braking (Multi-Collision Brake,
  // scales physically as F/m and acts while entangled inside the shelter footprint so a 1.5t sedan halts
  // right inside the collapsed shelter ruins while a 14t bus plows straight through and exits the ruins!)
  if (summary_.buckled_columns >= 1 && cur_v > 0.12) {
    const double d_ruins = std::hypot(veh_x_ - roof_.cx, veh_z_ - roof_.cz);
    double f_brake_n = 26000.0;
    if (cfg_.angle_mode == StopImpactAngleMode::BroadsideEndSwipe) {
      f_brake_n = 10500.0;
    } else if (roof_.collapsed_pancake && d_ruins < 3.4) {
      f_brake_n = 58000.0;  // Collapsed steel roof frame + bent columns snagging hood/A-pillars inside shelter footprint
    } else if (d_ruins >= 3.4) {
      f_brake_n = 9500.0;   // Vehicle exited shelter ruins -> normal rolling/skid resistance only
    }
    const double a_brake = f_brake_n / std::max(800.0, veh_mass_kg_);
    const double v_next = std::max(0.0, cur_v - a_brake * dt);
    cur_v = v_next;
    veh_vx_ = dir_x * cur_v;
    veh_vz_ = dir_z * cur_v;
  }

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
      // Solid-body car-to-column sweep: if the vehicle body drives over a column's base footprint,
      // that column CANNOT stay anchored through the engine/cabin — it shears off and is pushed cleanly
      // outside the car's fender or ahead of the bumper!
      {
        double clx = 0.0, cly = 0.0, clz = 0.0;
        worldToCarLocal(col.base_x + col.shift_x, summary_.kerb_height_m + 0.45, col.base_z + col.shift_z, clx, cly, clz);
        const double hw_c = veh_half_w_m_ + 0.16;
        const double hl_c = veh_half_l_m_ + 0.14;
        if (std::abs(clx) < hw_c && std::abs(clz) < hl_c) {
          col.sheared_base = true;
          col.buckled = true;
          col.kink_deg = std::max(col.kink_deg, 58.0);
          const double side = (clx >= 0.0) ? 1.0 : -1.0;
          if (clz > hl_c - 0.55) {
            clz = hl_c + 0.08;
          } else {
            clx = side * (hw_c + 0.08);
          }
          double nwx = 0.0, nwy = 0.0, nwz = 0.0;
          carLocalToWorld(clx, cly, clz, nwx, nwy, nwz);
          col.shift_x = nwx - col.base_x;
          col.shift_z = nwz - col.base_z;
        }
      }

      if (col.label == "zeichen_224_pole" && col.buckled) summary_.sign_224_knocked = true;
      if (col.label == "dfi_board_pole" && col.buckled) summary_.dfi_board_knocked = true;
    } else if (!col.is_round_pole && roof_.collapsed_pancake) {
      // Coupled welded/bolted portal sway drag: the collapsing steel roof pulls ALL remaining shelter columns
      // over into pronounced plastic hinges (no untouched ramrod-straight posts sticking out of a collapsed shelter!)
      // Ensure columns beside the car lean OUTWARD away from the vehicle rather than slicing into its side doors!
      const double dist_to_veh = std::hypot(col.base_x - veh_x_, col.base_z - veh_z_);
      const double sway_target_deg = std::clamp(72.0 - dist_to_veh * 6.5, 40.0, 72.0);
      if (col.kink_deg < sway_target_deg) {
        double away_x = col.base_x - veh_x_;
        double away_z = col.base_z - veh_z_;
        const double al = std::max(0.25, std::hypot(away_x, away_z));
        col.lean_dir_x = dir_x * 0.55 + (away_x / al) * 0.65;
        col.lean_dir_z = dir_z * 0.55 + (away_z / al) * 0.65;
        col.kink_deg = std::min(sway_target_deg, col.kink_deg + 190.0 * dt);
        col.twist_deg = std::min(56.0, col.twist_deg + 90.0 * dt);
        col.dent_mm = std::min(col.width_mm * 0.44, col.dent_mm + 55.0 * dt);
        col.damage_01 = std::min(1.0, col.kink_deg / 60.0);
        col.buckled = (col.kink_deg > 16.0);
      }
      // If the car later overlaps this column's base footprint, shear & sweep it cleanly outside the car!
      double clx = 0.0, cly = 0.0, clz = 0.0;
      worldToCarLocal(col.base_x + col.shift_x, summary_.kerb_height_m + 0.45, col.base_z + col.shift_z, clx, cly, clz);
      const double hw_c = veh_half_w_m_ + 0.16;
      const double hl_c = veh_half_l_m_ + 0.14;
      if (std::abs(clx) < hw_c && std::abs(clz) < hl_c) {
        col.sheared_base = true;
        const double side = (clx >= 0.0) ? 1.0 : -1.0;
        clx = side * (hw_c + 0.08);
        double nwx = 0.0, nwy = 0.0, nwz = 0.0;
        carLocalToWorld(clx, cly, clz, nwx, nwy, nwz);
        col.shift_x = nwx - col.base_x;
        col.shift_z = nwz - col.base_z;
      }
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
      roof_.drop_m = std::min(target_drop, roof_.drop_m + 3.1 * dt);
      roof_.cy = summary_.kerb_height_m + kRoofYM + 0.06 - roof_.drop_m;
      roof_.cx = std::clamp(roof_.cx + dir_x * std::min(1.5, cur_v * 0.14) * dt, -1.05, 1.05);
      roof_.cz = std::clamp(roof_.cz + dir_z * std::min(1.5, cur_v * 0.14) * dt, -0.75, 1.05);
      roof_.roll_rad = std::clamp(roof_.roll_rad + ((avg_fx < 0.0) ? 0.92 : -0.92) * dt, -0.58, 0.58);
      roof_.pitch_rad = std::clamp(roof_.pitch_rad + ((avg_fz < 0.0) ? -0.74 : 0.74) * dt, -0.52, 0.52);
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
      // Real solid-body collision rejection against the 3D vehicle hull (using full furniture extents so long bench slats & Citylight box never poke inside!)
      const double deb_rad = (d.label == "citylight_poster_box") ? 0.62
                           : (d.label == "bench_wood_slat" ? 0.42
                           : (d.label == "steel_litter_bin" ? 0.30
                           : std::clamp(0.5 * std::min(d.sx, std::min(d.sy, d.sz)) + 0.10, 0.10, 0.38)));
      resolvePointCarBounce(d.x, d.y, d.z, d.vx, d.vy, d.vz, deb_rad, 0.34);
      if (d.is_glass_shard) ++shards_flying;
      if (d.label == "bench_wood_slat") ++broken_slats;
    }
  }

  // 4b. Step 384 true 3D Voronoi glass prisms & shimmering glass-powder spall cloud with solid-body car bounce!
  int voronoi_flying = 0;
  for (auto& sh : voronoi_shards_) {
    if (!sh.detached || time_s_ < sh.arrival_s) {
      // Even before curtain wave arrives, if the car nose physically contacts an intact shard, bounce it outside!
      if (isPointInsideCarHull(sh.px, sh.py, sh.pz, -0.14)) {
        sh.detached = true;
        sh.arrival_s = time_s_;
        resolvePointCarBounce(sh.px, sh.py, sh.pz, sh.vx, sh.vy, sh.vz, 0.16, 0.30);
      }
      if (!sh.detached || time_s_ < sh.arrival_s) continue;
    }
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
    resolvePointCarBounce(sh.px, sh.py, sh.pz, sh.vx, sh.vy, sh.vz, 0.16, 0.28);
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
    resolvePointCarBounce(pt.x, pt.y, pt.z, pt.vx, pt.vy, pt.vz, 0.08, 0.25);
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
  summary_.hood_crush_01 = std::clamp(summary_.energy_absorbed_kj / 48.0, 0.0, 0.88);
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

// =================================================================================================
// Unified Exact 3D Vehicle Solid-Body Collision Envelope (matches carBody.cpp station-by-station!)
// Prevents ANY column, bent roof beam, lower sill rail, bench bracket, glass shard, or debris box
// from EVER clipping or passing through the vehicle's solid chassis, hood, windshield, or cabin!
// =================================================================================================
void DriveSimTransitStop3DSolver::worldToCarLocal(double wx, double wy, double wz,
                                                   double& lx, double& ly, double& lz) const noexcept {
  // Inverse of PE XYZ Euler rotation R = Rx(pitch) * Ry(yaw) * Rz(roll): R^T = Rz(-roll) * Ry(-yaw) * Rx(-pitch)
  const double dx = wx - veh_x_;
  const double dy = wy - veh_y_;
  const double dz = wz - veh_z_;
  const double cp = std::cos(-veh_pitch_), sp = std::sin(-veh_pitch_);
  const double cy = std::cos(-veh_yaw_),   sy = std::sin(-veh_yaw_);
  const double cr = std::cos(-veh_roll_),  sr = std::sin(-veh_roll_);
  // 1. Rx(-pitch)
  const double x1 = dx;
  const double y1 = dy * cp - dz * sp;
  const double z1 = dy * sp + dz * cp;
  // 2. Ry(-yaw)
  const double x2 = x1 * cy + z1 * sy;
  const double y2 = y1;
  const double z2 = -x1 * sy + z1 * cy;
  // 3. Rz(-roll)
  lx = x2 * cr - y2 * sr;
  ly = x2 * sr + y2 * cr;
  lz = z2;
}

void DriveSimTransitStop3DSolver::carLocalToWorld(double lx, double ly, double lz,
                                                   double& wx, double& wy, double& wz) const noexcept {
  // Forward PE XYZ Euler rotation R = Rx(pitch) * Ry(yaw) * Rz(roll)
  const double cp = std::cos(veh_pitch_), sp = std::sin(veh_pitch_);
  const double cy = std::cos(veh_yaw_),   sy = std::sin(veh_yaw_);
  const double cr = std::cos(veh_roll_),  sr = std::sin(veh_roll_);
  // 1. Rz(roll)
  const double x1 = lx * cr - ly * sr;
  const double y1 = lx * sr + ly * cr;
  const double z1 = lz;
  // 2. Ry(yaw)
  const double x2 = x1 * cy + z1 * sy;
  const double y2 = y1;
  const double z2 = -x1 * sy + z1 * cy;
  // 3. Rx(pitch) + translate
  wx = veh_x_ + x2;
  wy = veh_y_ + (y2 * cp - z2 * sp);
  wz = veh_z_ + (y2 * sp + z2 * cp);
}

double DriveSimTransitStop3DSolver::carProfileHeightAt(double lz) const noexcept {
  switch (cfg_.vehicle) {
    case StopVehiclePreset::CitaroBus14000kg:
      return 2.98;
    case StopVehiclePreset::ActrosTruck18000kg:
      return 3.12;
    case StopVehiclePreset::VwT4Van2400kg:
      if (lz <= 0.85) return 1.96;
      if (lz <= 1.50) {
        const double t = (lz - 0.85) / 0.65;
        return 1.96 + (1.12 - 1.96) * t;
      }
      return 1.12;
    case StopVehiclePreset::Passat3bg1500kg:
    default: {
      // Exact carshapes.cpp / pe_scene_bridge.cpp Passat 3BG silhouette (+0.14m crumpled hood ridge!)
      if (lz <= -1.24) return 1.00;
      if (lz <= -0.76) {
        const double t = (lz + 1.24) / 0.48;
        return 1.00 + (1.49 - 1.00) * t;
      }
      if (lz <= 0.36) return 1.49;
      if (lz <= 1.06) {
        const double t = (lz - 0.36) / 0.70;
        return 1.49 + (1.06 - 1.49) * t;
      }
      return 1.06;
    }
  }
}

bool DriveSimTransitStop3DSolver::isPointInsideCarHull(double wx, double wy, double wz, double shrink_m) const noexcept {
  double lx = 0.0, ly = 0.0, lz = 0.0;
  worldToCarLocal(wx, wy, wz, lx, ly, lz);
  const double hw = std::max(0.1, veh_half_w_m_ + 0.02 - shrink_m);
  const double hl = std::max(0.1, veh_half_l_m_ + 0.03 - shrink_m);
  if (std::abs(lx) >= hw || std::abs(lz) >= hl) return false;
  const double h_top = std::max(0.1, carProfileHeightAt(lz) - shrink_m);
  return (ly > std::max(0.0, shrink_m) && ly < h_top);
}

void DriveSimTransitStop3DSolver::resolvePointCarBounce(double& px, double& py, double& pz,
                                                        double& vx, double& vy, double& vz,
                                                        double radius_m, double restitution) const noexcept {
  double lx = 0.0, ly = 0.0, lz = 0.0;
  worldToCarLocal(px, py, pz, lx, ly, lz);
  const double hw = veh_half_w_m_ + 0.03 + radius_m;
  const double hl = veh_half_l_m_ + 0.04 + radius_m;
  if (std::abs(lx) >= hw || std::abs(lz) >= hl) return;
  const double h_top = carProfileHeightAt(lz) + radius_m;
  if (ly <= -0.02 || ly >= h_top) return;

  // Choose shallowest exterior face normal (top hood/roof +Y, side ±X, front/rear ±Z)
  const double pen_top = h_top - ly;
  const double pen_x = hw - std::abs(lx);
  const double pen_z = hl - std::abs(lz);
  double nlx = 0.0, nly = 0.0, nlz = 0.0;
  if (pen_top <= pen_x && pen_top <= pen_z && ly > 0.35) {
    ly = h_top + 0.015;
    nly = 1.0;
  } else if (pen_x <= pen_z) {
    const double sgn = (lx >= 0.0) ? 1.0 : -1.0;
    lx = sgn * (hw + 0.015);
    nlx = sgn;
  } else {
    const double sgn = (lz >= 0.0) ? 1.0 : -1.0;
    lz = sgn * (hl + 0.015);
    nlz = sgn;
  }
  carLocalToWorld(lx, ly, lz, px, py, pz);

  // Transform outward normal to world & reflect relative velocity cleanly off the solid car shell!
  double wx0 = 0.0, wy0 = 0.0, wz0 = 0.0;
  double wx1 = 0.0, wy1 = 0.0, wz1 = 0.0;
  carLocalToWorld(0.0, 0.0, 0.0, wx0, wy0, wz0);
  carLocalToWorld(nlx, nly, nlz, wx1, wy1, wz1);
  const double nwx = wx1 - wx0, nwy = wy1 - wy0, nwz = wz1 - wz0;
  const double rvx = vx - veh_vx_, rvy = vy - veh_vy_, rvz = vz - veh_vz_;
  const double vn = rvx * nwx + rvy * nwy + rvz * nwz;
  if (vn < 0.0) {
    const double imp = -(1.0 + restitution) * vn;
    vx += imp * nwx;
    vy += imp * nwy;
    vz += imp * nwz;
  }
}

double DriveSimTransitStop3DSolver::computeRoofGlobalLiftY() const noexcept {
  const double W = summary_.shelter_width_m;
  const double hrw = 0.5 * (W + 0.20);
  const double hrd = 0.5 * (kShelterDepthM + 0.30);
  const double coll = std::clamp(roof_.drop_m / 1.15, 0.0, 1.15);
  if (coll <= 0.01 || std::hypot(veh_x_ - roof_.cx, veh_z_ - roof_.cz) >= hrw + veh_half_l_m_ + 0.5) return 0.0;

  double global_lift_y = 0.0;
  const double hw_chk = veh_half_w_m_ + 0.16;
  const double hl_chk = veh_half_l_m_ + 0.16;
  float dummy = 0.0f;
  for (int iz = -2; iz <= 2; ++iz) {
    const double qlz = hrd * (static_cast<double>(iz) / 2.0);
    for (int ix = -4; ix <= 4; ++ix) {
      const double qlx = hrw * (static_cast<double>(ix) / 4.0);
      const auto pt = deformRoofWorldPt(qlx, -0.11, qlz, dummy, 0.0);
      double clx = 0.0, cly = 0.0, clz = 0.0;
      worldToCarLocal(pt[0], pt[1], pt[2], clx, cly, clz);
      if (std::abs(clx) < hw_chk && std::abs(clz) < hl_chk) {
        const double safe_cly = carProfileHeightAt(std::clamp(clz, -veh_half_l_m_, veh_half_l_m_)) + 0.13;
        if (cly < safe_cly) global_lift_y = std::max(global_lift_y, safe_cly - cly);
      }
    }
  }
  return global_lift_y;
}

std::array<double, 3> DriveSimTransitStop3DSolver::deformRoofWorldPt(double lx, double ly, double lz,
                                                                     float& strain_out,
                                                                     double cached_lift_y) const noexcept {
  const double W = summary_.shelter_width_m;
  const double kh = summary_.kerb_height_m;
  const double hrw = 0.5 * (W + 0.20);
  const double hrd = 0.5 * (kShelterDepthM + 0.30);
  const double coll = std::clamp(roof_.drop_m / 1.15, 0.0, 1.15);
  const double base_y = (roof_.drop_m > 0.001) ? roof_.cy : (kh + kRoofYM + 0.06);

  // 1. TRUE RIGID-PLASTIC INEXTENSIBLE V-HINGE ROOF COLLAPSE (exact arc-length integration -> < 1% steel stretch!):
  const double x_h = std::clamp(veh_x_ - roof_.cx, -0.45 * hrw, 0.45 * hrw);
  const double theta_l = coll * 0.26;  // ~15 deg rigid-plastic downward fold on struck left wing
  const double theta_r = coll * 0.21;  // ~12 deg rigid-plastic downward fold on right wing
  const double p_eff = roof_.pitch_rad * 0.22;
  const double r_eff = roof_.roll_rad * 0.14;
  const double cp = std::cos(p_eff), sp = std::sin(p_eff);
  const double cr = std::cos(r_eff), sr = std::sin(r_eff);

  const double dx_h = lx - x_h;
  const double kink_env = std::exp(-(dx_h * dx_h) / 0.55);
  double px = x_h;
  double py = ly;
  constexpr int kArcSteps = 12;
  const double ds = dx_h / static_cast<double>(kArcSteps);
  for (int k = 0; k < kArcSteps; ++k) {
    const double s_mid = (static_cast<double>(k) + 0.5) * ds;
    const double th_max = (s_mid < 0.0) ? theta_l : theta_r;
    const double phi = th_max * std::tanh(std::abs(s_mid) / 0.22);
    px += ds * std::cos(phi);
    py -= std::abs(ds) * std::sin(phi);
  }
  py -= 0.030 * coll * (lx / std::max(0.5, hrw)) * (lz / std::max(0.4, hrd));
  const double pz = lz + 0.060 * coll * kink_env * std::exp(-std::pow((lz + hrd) / 0.70, 2.0));
  const double y1 = py * cp - pz * sp;
  const double z1 = py * sp + pz * cp;
  const double x2 = px * cr - y1 * sr;
  const double y2 = px * sr + y1 * cr;

  const double lift_y = (cached_lift_y >= 0.0) ? cached_lift_y : computeRoofGlobalLiftY();
  std::array<double, 3> wp = {roof_.cx + x2, base_y + y2 + lift_y, roof_.cz + z1};
  if (wp[1] < kh + 0.07) wp[1] = kh + 0.07;

  strain_out = static_cast<float>(std::clamp(coll * (0.65 * kink_env + 0.25) + (lift_y > 0.02 ? 0.35 : 0.0), 0.0, 1.0));
  return wp;
}

double DriveSimTransitStop3DSolver::roofMaxBeamStretchFrac() const noexcept {
  if (roof_.mass_kg < 1.0) return 0.0;
  const double hrw = 0.5 * (summary_.shelter_width_m + 0.20);
  const double hrd = 0.5 * (kShelterDepthM + 0.30);
  const double lift_y = computeRoofGlobalLiftY();
  double max_stretch = 0.0;
  for (const double z_beam : {-hrd + 0.035, hrd - 0.035}) {
    constexpr int kSeg = 30;
    const double seg0 = (2.0 * hrw) / static_cast<double>(kSeg);
    float dummy = 0.0f;
    auto prev = deformRoofWorldPt(-hrw, 0.0, z_beam, dummy, lift_y);
    for (int s = 1; s <= kSeg; ++s) {
      const double lx = -hrw + (2.0 * hrw) * static_cast<double>(s) / static_cast<double>(kSeg);
      const auto cur = deformRoofWorldPt(lx, 0.0, z_beam, dummy, lift_y);
      const double seg1 = std::hypot(cur[0] - prev[0], std::hypot(cur[1] - prev[1], cur[2] - prev[2]));
      max_stretch = std::max(max_stretch, std::abs(seg1 - seg0) / seg0);
      prev = cur;
    }
  }
  return max_stretch;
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
  // Override rainbow FEM stress map with authentic painted anthracite / galvanized steel + bright scraped buckle creases!
  const double lx = col.lean_dir_x;
  const double lz = col.lean_dir_z;
  const double ll = std::max(1e-6, std::hypot(lx, lz));
  const double ca = lx / ll;
  const double sa = lz / ll;
  const double ox = col.base_x + col.shift_x;
  const double oy = summary_.kerb_height_m;
  const double oz = col.base_z + col.shift_z;
  const bool is_galv = (col.label == "zeichen_224_pole");
  const float br = is_galv ? 0.64f : 0.14f;
  const float bg = is_galv ? 0.66f : 0.16f;
  const float bb = is_galv ? 0.68f : 0.18f;
  const double kink_y = std::clamp(veh_bumper_h_m_, 0.25, 1.0);
  const double kink_fac = std::clamp(col.kink_deg / 50.0, 0.0, 1.0);

  // Determine a single consistent exterior deflection side for this column so it wraps smoothly OUTSIDE the car!
  double base_clx = 0.0, base_cly = 0.0, base_clz = 0.0;
  worldToCarLocal(ox, oy + 0.4, oz, base_clx, base_cly, base_clz);
  const double side_sign = (base_clx >= 0.0) ? 1.0 : -1.0;
  const double hw_col = veh_half_w_m_ + 0.10;
  const double hl_col = veh_half_l_m_ + 0.10;

  for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
    const double px = mesh.positions[i];
    const double py = mesh.positions[i + 1];
    const double pz = mesh.positions[i + 2];
    double wx = ox + px * ca - pz * sa;
    double wy = oy + py;
    double wz = oz + px * sa + pz * ca;

    // Ironclad vertex-level solid-body contact constraint with rounded shoulder: NEVER allow any column vertex or chord inside the car!
    double clx = 0.0, cly = 0.0, clz = 0.0;
    worldToCarLocal(wx, wy, wz, clx, cly, clz);
    if (std::abs(clx) < hw_col + 0.06 && std::abs(clz) < hl_col + 0.06) {
      const double h_top = carProfileHeightAt(std::clamp(clz, -veh_half_l_m_, veh_half_l_m_)) + 0.12;
      if (cly > -0.02 && cly < h_top) {
        if (cly > h_top - 0.24) {
          cly = h_top + 0.03;  // Upper column tip bends cleanly OVER the roof/hood with full margin
        } else if (base_clz > hl_col - 0.50 && clz > 0.0) {
          clz = hl_col + 0.06;  // Struck front column bends cleanly AHEAD of the crumpled nose
        } else {
          clx = side_sign * (hw_col + 0.06);  // Side column wraps smoothly OUTSIDE the fender/door
        }
        carLocalToWorld(clx, cly, clz, wx, wy, wz);
      }
    }

    mesh.positions[i] = static_cast<float>(wx);
    mesh.positions[i + 1] = static_cast<float>(wy);
    mesh.positions[i + 2] = static_cast<float>(wz);
    // Bright scraped bare steel & crease shading right around the plastic hinge buckle zone!
    const double dy = py - kink_y;
    const double scrape = kink_fac * std::exp(-(dy * dy) / 0.045);
    const double base_tear = (col.sheared_base && py < 0.18) ? 0.85 : 0.0;
    const float sc = static_cast<float>(std::clamp(std::max(scrape * 0.72, base_tear), 0.0, 0.85));
    if (i + 2 < mesh.colors.size()) {
      mesh.colors[i]     = br + (0.76f - br) * sc;
      mesh.colors[i + 1] = bg + (0.79f - bg) * sc;
      mesh.colors[i + 2] = bb + (0.83f - bb) * sc;
    }
  }
  return mesh;
}

// Plastically bent, twisted, V-kinked 3D anthracite steel shelter roof frame, 3 purlins, lower/upper rails & bench brackets!
TubeShellMeshData DriveSimTransitStop3DSolver::buildDeformedRoofFrameMesh() const {
  TubeShellMeshData out{};
  if (roof_.mass_kg < 1.0) return out;

  const double W = summary_.shelter_width_m;
  const double hw = 0.5 * W;
  const double hd = 0.5 * kShelterDepthM;
  const double kh = summary_.kerb_height_m;
  const double rw = W + 0.20;
  const double rd = kShelterDepthM + 0.30;
  const double hrw = 0.5 * rw;
  const double hrd = 0.5 * rd;
  const double coll = std::clamp(roof_.drop_m / 1.15, 0.0, 1.15);
  const double roof_lift_y = computeRoofGlobalLiftY();
  const double hw_rail = veh_half_w_m_ + 0.14;
  const double hl_rail = veh_half_l_m_ + 0.14;

  // Helper to emit a high-resolution plastically deformable rectangular steel beam from (x0,y0,z0) to (x1,y1,z1)
  auto emitBeam = [&](double x0, double y0, double z0, double x1, double y1, double z1,
                      double bw, double bh, int segs, bool use_roof_deform,
                      float base_r, float base_g, float base_b) {
    const double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const double len = std::max(1e-5, std::hypot(dx, std::hypot(dy, dz)));
    const double tx = dx / len, ty = dy / len, tz = dz / len;
    double ux = -tz, uy = 0.0, uz = tx;
    const double ul = std::hypot(ux, uz);
    if (ul < 1e-4) { ux = 1.0; uy = 0.0; uz = 0.0; }
    else { ux /= ul; uz /= ul; }
    const double vx = uy * tz - uz * ty;
    const double vy = uz * tx - ux * tz;
    const double vz = ux * ty - uy * tx;

    const std::array<std::array<double, 2>, 4> prof = {{{-0.5 * bw, -0.5 * bh}, {0.5 * bw, -0.5 * bh},
                                                        {0.5 * bw,  0.5 * bh}, {-0.5 * bw,  0.5 * bh}}};
    struct VPt { std::array<double, 3> p; float r, g, b; };
    std::vector<std::array<VPt, 4>> rings(static_cast<std::size_t>(segs + 1));
    for (int s = 0; s <= segs; ++s) {
      const double f = static_cast<double>(s) / static_cast<double>(segs);
      const double cx = x0 + dx * f, cy = y0 + dy * f, cz = z0 + dz * f;
      for (int c = 0; c < 4; ++c) {
        const double px = cx + ux * prof[static_cast<std::size_t>(c)][0] + vx * prof[static_cast<std::size_t>(c)][1];
        const double py = cy + uy * prof[static_cast<std::size_t>(c)][0] + vy * prof[static_cast<std::size_t>(c)][1];
        const double pz = cz + uz * prof[static_cast<std::size_t>(c)][0] + vz * prof[static_cast<std::size_t>(c)][1];
        float strain = 0.0f;
        std::array<double, 3> wp = {px, py, pz};
        if (use_roof_deform) {
          wp = deformRoofWorldPt(px, py, pz, strain, roof_lift_y);
        } else {
          // Lower platform glazing sill rails & bench brackets push strictly OUTSIDE the car's 3D hull (zero wheel/floor clipping!)
          const double d_car = std::hypot(px - veh_x_, pz - veh_z_);
          const double push = coll * 0.55 * std::exp(-(d_car * d_car) / 2.6);
          wp[0] += std::sin(veh_yaw_) * push;
          wp[1] += 0.10 * push * std::sin(f * 3.14159);
          wp[2] += std::cos(veh_yaw_) * push;
          double clx = 0.0, cly = 0.0, clz = 0.0;
          worldToCarLocal(wp[0], wp[1], wp[2], clx, cly, clz);
          if (std::abs(clx) < hw_rail && std::abs(clz) < hl_rail && cly > -0.05 && cly < 1.55) {
            const double px_out = hw_rail - std::abs(clx);
            const double pz_out = hl_rail - std::abs(clz);
            if (px_out <= pz_out) {
              clx = (clx >= 0.0 ? 1.0 : -1.0) * (hw_rail + 0.02);
            } else {
              clz = (clz >= 0.0 ? 1.0 : -1.0) * (hl_rail + 0.02);
            }
            carLocalToWorld(clx, cly, clz, wp[0], wp[1], wp[2]);
            wp[1] = std::max(wp[1], kh + 0.04);
            strain = 0.90f;
          } else {
            strain = static_cast<float>(std::clamp(push * 1.4, 0.0, 0.9));
          }
        }
        const float sc = strain * 0.72f;
        rings[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = {
            wp, base_r + (0.76f - base_r) * sc, base_g + (0.79f - base_g) * sc, base_b + (0.83f - base_b) * sc};
      }
    }
    auto emitFlatQuad = [&](const VPt& a, const VPt& b, const VPt& c, const VPt& d) {
      const std::uint32_t bi = static_cast<std::uint32_t>(out.positions.size() / 3);
      for (const auto& q : {a, b, c, d}) {
        out.positions.push_back(static_cast<float>(q.p[0]));
        out.positions.push_back(static_cast<float>(q.p[1]));
        out.positions.push_back(static_cast<float>(q.p[2]));
        out.colors.push_back(q.r); out.colors.push_back(q.g); out.colors.push_back(q.b);
      }
      out.indices.push_back(bi); out.indices.push_back(bi + 1); out.indices.push_back(bi + 2);
      out.indices.push_back(bi); out.indices.push_back(bi + 2); out.indices.push_back(bi + 3);
    };
    for (int s = 0; s < segs; ++s) {
      const auto& r0 = rings[static_cast<std::size_t>(s)];
      const auto& r1 = rings[static_cast<std::size_t>(s + 1)];
      // If a ground-level lower sill rail was plowed right through by the car, snap it cleanly into two bent halves
      // with torn end-caps on each side of the car instead of bridging a quad across the vehicle body!
      if (!use_roof_deform) {
        const double mx = 0.5 * (r0[0].p[0] + r1[0].p[0]);
        const double my = 0.5 * (r0[0].p[1] + r1[0].p[1]);
        const double mz = 0.5 * (r0[0].p[2] + r1[0].p[2]);
        const double seg_len = std::hypot(r1[0].p[0] - r0[0].p[0], std::hypot(r1[0].p[1] - r0[0].p[1], r1[0].p[2] - r0[0].p[2]));
        if (isPointInsideCarHull(mx, my, mz, -0.04) || seg_len > 0.65) {
          emitFlatQuad(r0[0], r0[1], r0[2], r0[3]);
          emitFlatQuad(r1[0], r1[3], r1[2], r1[1]);
          continue;
        }
      }
      for (int c = 0; c < 4; ++c) {
        const std::size_t cn = static_cast<std::size_t>((c + 1) % 4);
        emitFlatQuad(r0[static_cast<std::size_t>(c)], r1[static_cast<std::size_t>(c)], r1[cn], r0[cn]);
      }
    }
    emitFlatQuad(rings.front()[0], rings.front()[3], rings.front()[2], rings.front()[1]);
    emitFlatQuad(rings.back()[0], rings.back()[1], rings.back()[2], rings.back()[3]);
  };

  // Exact stopmodels.cpp roof fascia perimeter beams (height=0.12m, thickness=0.07m) — 30-segment plastically deformable!
  const float ar = 0.14f, ag = 0.16f, ab = 0.18f;  // Deep painted ANTHRACITE steel (contrasts sharply with bright bare-metal hinge scrapes!)
  emitBeam(-hrw, 0.0, -hrd + 0.035,  hrw, 0.0, -hrd + 0.035, 0.07, 0.12, 30, true, ar, ag, ab);  // Front fascia
  emitBeam(-hrw, 0.0,  hrd - 0.035,  hrw, 0.0,  hrd - 0.035, 0.07, 0.12, 30, true, ar, ag, ab);  // Rear fascia
  emitBeam(-hrw + 0.035, 0.0, -hrd, -hrw + 0.035, 0.0,  hrd, 0.07, 0.12, 20, true, ar, ag, ab);  // Left end beam
  emitBeam( hrw - 0.035, 0.0, -hrd,  hrw - 0.035, 0.0,  hrd, 0.07, 0.12, 20, true, ar, ag, ab);  // Right end beam
  // 3 internal roof purlins at x = {-hw/2, 0, +hw/2} (stopmodels.cpp line 957)
  for (double px : {-0.5 * hw, 0.0, 0.5 * hw}) {
    emitBeam(px, 0.01, -hrd + 0.07, px, 0.01, hrd - 0.07, 0.05, 0.06, 20, true, ar, ag, ab);
  }
  // Upper rear & right glazing tie rails beneath roof frame
  emitBeam(-hw + 0.035, -0.10, hd - 0.035 + 0.07, hw - 0.035, -0.10, hd - 0.035 + 0.07, 0.04, 0.055, 26, true, ar, ag, ab);
  emitBeam( hw - 0.035, -0.10, -hd + 0.07,        hw - 0.035, -0.10, hd + 0.04,         0.04, 0.055, 16, true, ar, ag, ab);
  // Bright linear white ceiling lamp bar under front roof overhang (bends with front beam!)
  emitBeam(-(hw - 0.15), -0.075, -hrd + 0.255, (hw - 0.15), -0.075, -hrd + 0.255, 0.04, 0.026, 22, true, 0.96f, 0.98f, 1.00f);

  // Lower platform glazing sill rails (bend & rip cleanly OUTSIDE the car hull instead of cutting through wheels!)
  emitBeam(-hw + 0.035, kh + 0.09, hd - 0.035, hw - 0.035, kh + 0.09, hd - 0.035, 0.04, 0.055, 28, false, ar, ag, ab);
  emitBeam( hw - 0.035, kh + 0.09, -hd + 0.035, hw - 0.035, kh + 0.09, hd - 0.035, 0.04, 0.055, 18, false, ar, ag, ab);

  // Bent steel bench brackets (fold over cleanly outside the car!)
  for (double bx : {-hw + 0.67, hw - 0.47}) {
    const double b_push = coll * 0.48 * std::exp(-std::pow((bx - veh_x_) / 2.2, 2.0));
    emitBeam(bx, kh, hd - 0.275, bx + std::sin(veh_yaw_) * b_push, kh + 0.41 * (1.0 - 0.45 * coll),
             hd - 0.275 + std::cos(veh_yaw_) * b_push, 0.05, 0.05, 6, false, ar, ag, ab);
  }
  return out;
}

// Plastically warped, spiderweb-cracked VSG laminated roof glass canopy conforming 1-to-1 to the bent roof frame!
FracturedGlassMeshData DriveSimTransitStop3DSolver::buildDeformedRoofGlassMesh() const {
  FracturedGlassMeshData out{};
  if (roof_.mass_kg < 1.0) return out;

  const double W = summary_.shelter_width_m;
  const double hw = 0.5 * (W + 0.04);
  const double hd = 0.5 * (kShelterDepthM + 0.14);
  const double roof_lift_y = computeRoofGlobalLiftY();

  constexpr int kNx = 24, kNz = 12;
  std::vector<std::array<float, 3>> grid(static_cast<std::size_t>((kNx + 1) * (kNz + 1)));
  for (int iz = 0; iz <= kNz; ++iz) {
    const double lz = -hd + (static_cast<double>(iz) / static_cast<double>(kNz)) * (2.0 * hd);
    for (int ix = 0; ix <= kNx; ++ix) {
      const double lx = -hw + (static_cast<double>(ix) / static_cast<double>(kNx)) * (2.0 * hw);
      float dummy = 0.0f;
      const auto wp = deformRoofWorldPt(lx, 0.035, lz, dummy, roof_lift_y);
      grid[static_cast<std::size_t>(iz * (kNx + 1) + ix)] = {
          static_cast<float>(wp[0]), static_cast<float>(wp[1] + 0.015), static_cast<float>(wp[2])};
    }
  }
  const float frost_roof = roof_.glass_cracked ? 0.24f : 0.12f;
  for (int iz = 0; iz < kNz; ++iz) {
    for (int ix = 0; ix < kNx; ++ix) {
      const auto& p0 = grid[static_cast<std::size_t>(iz * (kNx + 1) + ix)];
      const auto& p1 = grid[static_cast<std::size_t>(iz * (kNx + 1) + ix + 1)];
      const auto& p2 = grid[static_cast<std::size_t>((iz + 1) * (kNx + 1) + ix)];
      const auto& p3 = grid[static_cast<std::size_t>((iz + 1) * (kNx + 1) + ix + 1)];
      auto pushT = [&](const std::array<float, 3>& a, const std::array<float, 3>& b, const std::array<float, 3>& c) {
        float nx = 0.0f, ny = 1.0f, nz = 0.0f;
        stopFaceNormal(a, b, c, nx, ny, nz);
        const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3);
        for (const auto& q : {a, b, c}) {
          out.positions.push_back(q[0]); out.positions.push_back(q[1]); out.positions.push_back(q[2]);
          out.normals.push_back(nx); out.normals.push_back(ny); out.normals.push_back(nz);
          out.colors.push_back(roof_.glass_cracked ? 0.35f : 0.0f);
          out.colors.push_back(frost_roof);
          out.colors.push_back(0.0f);
        }
        out.indices.push_back(base); out.indices.push_back(base + 1); out.indices.push_back(base + 2);
      };
      pushT(p0, p2, p1);
      pushT(p1, p2, p3);
      // Emit crisp laminated VSG spiderweb cracks across the bent roof canopy once roof cracks!
      if (roof_.glass_cracked && ((ix + iz) % 2 == 0)) {
        auto pushL = [&](const std::array<float, 3>& a, const std::array<float, 3>& b) {
          out.crack_line_pos.push_back(a[0]); out.crack_line_pos.push_back(a[1] + 0.015f); out.crack_line_pos.push_back(a[2]);
          out.crack_line_pos.push_back(b[0]); out.crack_line_pos.push_back(b[1] + 0.015f); out.crack_line_pos.push_back(b[2]);
          for (int e = 0; e < 2; ++e) {
            out.crack_line_col.push_back(0.95f); out.crack_line_col.push_back(0.98f); out.crack_line_col.push_back(1.0f);
          }
        };
        pushL(p0, p3);
        pushL(p1, p2);
      }
    }
  }
  return out;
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

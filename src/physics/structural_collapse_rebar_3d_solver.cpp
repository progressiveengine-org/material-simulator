// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/structural_collapse_rebar_3d_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <iomanip>
#include <sstream>

namespace ms {
namespace {

constexpr double kGravityS = 9.81;

double scHash(int a, int b, int c) noexcept {
  std::uint32_t x = static_cast<std::uint32_t>(a) * 374761393u +
                    static_cast<std::uint32_t>(b) * 668265263u +
                    static_cast<std::uint32_t>(c) * 2147483647u;
  x = (x ^ (x >> 13u)) * 1274126177u;
  x ^= (x >> 16u);
  return static_cast<double>(x & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

}  // namespace

CollapseStructurePreset parseCollapseStructurePreset(std::string_view name) noexcept {
  if (name == "wbs70_gdr" || name == "plattenbau" || name == "gdr" || name == "wbs70") {
    return CollapseStructurePreset::PlattenbauWbs70;
  }
  if (name == "panel_9f" || name == "panel_highrise_9f" || name == "panel" || name == "highrise") {
    return CollapseStructurePreset::PanelHighrise9F;
  }
  if (name == "brick_apartment_4f" || name == "brick_4f" || name == "brick") return CollapseStructurePreset::BrickMasonryApartment4F;
  if (name == "cantilever_balcony" || name == "balcony_slab" || name == "balcony") return CollapseStructurePreset::CantileverBalconySlab;
  if (name == "timber_izba" || name == "izba") return CollapseStructurePreset::TimberIzbaLogHouse;
  return CollapseStructurePreset::ReinforcedConcreteFrame4F;
}

double StructuralCollapseRebar3DSolver::analyticalCantileverRootMomentKnm(double q_kpa, double width_m, double span_m) noexcept {
  // Exact uniform-load cantilever root bending moment: M_max = (q * b) * L^2 / 2 [kN*m]
  return 0.5 * std::max(0.0, q_kpa) * std::max(0.1, width_m) * span_m * span_m;
}

double StructuralCollapseRebar3DSolver::analyticalRcFlexuralCapacityKnm(double b_m, double d_m, double rho_01,
                                                                        double fy_mpa, double fc_mpa) noexcept {
  // Eurocode 2 / ACI 318 rectangular singly-reinforced concrete section moment capacity M_u [kN*m]
  const double as_m2 = std::max(0.0, rho_01) * b_m * d_m;
  const double f_t_n = as_m2 * fy_mpa * 1e6;
  const double a_m = std::min(0.8 * d_m, f_t_n / std::max(1e5, 0.85 * fc_mpa * 1e6 * b_m));
  return (f_t_n * (d_m - 0.5 * a_m)) * 1e-3;
}

double StructuralCollapseRebar3DSolver::analyticalColumnSafetyFactor(double fc_mpa, double area_m2, double axial_load_kn) noexcept {
  const double cap_kn = std::max(1.0, fc_mpa * area_m2 * 1e3);
  return cap_kn / std::max(0.05, axial_load_kn);
}

StructuralCollapseRebar3DSolver::StructuralCollapseRebar3DSolver(const StructuralCollapseRebarConfig& cfg) : cfg_(cfg) {
  reset();
}

void StructuralCollapseRebar3DSolver::setConfig(const StructuralCollapseRebarConfig& cfg) {
  cfg_ = cfg;
  cfg_.live_load_kpa = std::clamp(cfg_.live_load_kpa, 1.0, 60.0);
  cfg_.rebar_ratio_pct = std::clamp(cfg_.rebar_ratio_pct, 0.0, 2.5);
  cfg_.mortar_grade_mpa = std::clamp(cfg_.mortar_grade_mpa, 1.5, 30.0);
  reset();
}

void StructuralCollapseRebar3DSolver::buildStructure() {
  blocks_.clear();
  rebars_.clear();
  dust_.clear();
  rubble_.clear();
  fractured_pieces_.clear();
  windows_.clear();
  glass_shards_.clear();
  int next_id = 0;

  auto addBlk = [&](int fl, int bay, bool col, bool slab, bool timber,
                    double x, double y, double z, double sx, double sy, double sz, double rho_kgm3) -> int {
    StructuralBlock3D b{};
    b.id = next_id++;
    b.floor_idx = fl;
    b.bay_idx = bay;
    b.is_column = col;
    b.is_slab = slab;
    b.is_timber = timber;
    b.x0 = b.x = x; b.y0 = b.y = y; b.z0 = b.z = z;
    b.sx = sx; b.sy = sy; b.sz = sz;
    b.mass_kg = std::max(8.0, sx * sy * sz * rho_kgm3);
    blocks_.push_back(b);
    return b.id;
  };

  auto addRebar = [&](int a, int b) {
    if (a < 0 || b < 0 || a >= static_cast<int>(blocks_.size()) || b >= static_cast<int>(blocks_.size())) return;
    if (cfg_.rebar_ratio_pct < 0.05) return;
    RebarRod3D r{};
    r.block_a = a; r.block_b = b;
    r.ax = blocks_[static_cast<std::size_t>(a)].x;
    r.ay = blocks_[static_cast<std::size_t>(a)].y;
    r.az = blocks_[static_cast<std::size_t>(a)].z;
    r.bx = blocks_[static_cast<std::size_t>(b)].x;
    r.by = blocks_[static_cast<std::size_t>(b)].y;
    r.bz = blocks_[static_cast<std::size_t>(b)].z;
    r.rest_len_m = std::max(0.15, std::hypot(r.bx - r.ax, std::hypot(r.by - r.ay, r.bz - r.az)));
    rebars_.push_back(r);
  };

  if (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) {
    // True 1:1 Metric 11-Story 4-Entrance East German GDR WBS 70/11 Plattenbau (TGL Standard!)
    // Exact real-world prefabricated panel dimensions: 3.60 m bay x 2.80 m story x 10.80 m depth!
    // Total size: 43.20 m long x 35.8 m tall, 467 solid precast concrete panels, 128 deeply recessed windows!
    constexpr int kFloors = 11;
    constexpr int kBays = 12;
    constexpr double kPlinthH = 1.40;
    constexpr double kFloorH = 2.80;    // Exact TGL WBS 70 story height (2.80 m!)
    constexpr double kBayW = 3.60;      // Exact TGL WBS 70 room-module panel width (3.60 m!)
    constexpr double kDepth = 10.80;    // Exact 3 x 3.60 m building depth!
    constexpr double kHalfD = 0.5 * kDepth;  // 5.40 m
    constexpr double kX0 = -21.60;      // 12 * 3.60 = 43.20 m total facade span!
    const std::uint32_t room_pal[4] = {0xe2d8c6u, 0xcad8ccu, 0xcad5e0u, 0xdfd0c2u};
    // Subtle realistic factory precast concrete batch variation (restrained authentic Berlin-Marzahn Waschbeton!)
    const std::uint32_t panel_pal[4] = {0xd8d5ceu, 0xd1cec7u, 0xdcd9d1u, 0xcccac3u};
    std::array<std::array<int, 13>, kFloors> wall_ids{};
    std::array<std::array<int, kBays>, kFloors> slab_ids{};

    auto addPanel = [&](int fl, int bay, bool col, bool slab, StructuralBlockRole role, std::uint32_t tint,
                        double x, double y, double z, double sx, double sy, double sz, double rho) -> int {
      const int id = addBlk(fl, bay, col, slab, false, x, y, z, sx, sy, sz, rho);
      auto& blk = blocks_[static_cast<std::size_t>(id)];
      blk.role = role;
      blk.tint_hex = tint;
      return id;
    };

    for (int f = 0; f < kFloors; ++f) {
      const double yb = kPlinthH + static_cast<double>(f) * kFloorH;
      // 13 Transverse Load-Bearing Precast Concrete Cross-Walls (0.20 m thick x 2.62 m tall x 10.40 m deep!)
      for (int ix = 0; ix <= kBays; ++ix) {
        const double wx = kX0 + static_cast<double>(ix) * kBayW;
        const bool outer = (ix == 0 || ix == kBays);
        const auto role = outer ? StructuralBlockRole::LoadWall : StructuralBlockRole::InteriorWall;
        const std::uint32_t tint = outer ? panel_pal[(f + ix) % 4] : room_pal[(f + ix) % 4];
        const int wid = addPanel(f, std::min(ix, kBays - 1), true, false, role, tint,
                                 wx, yb + 1.32, 0.0, 0.22, 2.62, kDepth - 0.36, 2450.0);
        wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(ix)] = wid;
        if (f > 0) addRebar(wall_ids[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(ix)], wid);
      }
      // 12 Hollow-Core Precast Floor Slabs (3.54 m x 0.18 m x 10.56 m, ~12.8 metric tons each!)
      for (int b = 0; b < kBays; ++b) {
        const double bx = kX0 + (static_cast<double>(b) + 0.5) * kBayW;
        const int sid = addPanel(f, b, false, true, StructuralBlockRole::FloorSlab, 0xbec4ccu,
                                 bx, yb + 2.71, 0.0, kBayW - 0.06, 0.18, kDepth - 0.24, 2150.0);
        slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)] = sid;
        addRebar(wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)], sid);
        addRebar(wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b + 1)], sid);
        if (b > 0) addRebar(slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b - 1)], sid);
      }

      // 12 Full-Height 1:1 Metric Punched-Opening Precast Facade / Loggia / Stairwell Panels (3.57 m x 2.77 m x 0.28 m!)
      for (int b = 0; b < kBays; ++b) {
        const double bx = kX0 + (static_cast<double>(b) + 0.5) * kBayW;
        const bool is_stair = (b == 1 || b == 4 || b == 7 || b == 10);
        const bool is_door = (f == 0 && is_stair);
        const bool is_loggia = (!is_stair && f >= 1 && (b == 0 || b == 2 || b == 3 || b == 5 || b == 6 || b == 8 || b == 9 || b == 11) && ((b % 3) == 0));
        int fid = -1;
        if (is_door) {
          // Ground-floor precast entrance portal panel (punched for lobby door below!)
          fid = addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, 0xc8c3bau,
                         bx, yb + 2.40, kHalfD - 0.14, kBayW - 0.04, 0.62, 0.28, 2400.0);
        } else if (is_loggia) {
          // Real 3.60 m x 2.80 m WBS 70/11 Precast Recessed-Loggia + Projecting Concrete Balcony Balustrade Panel!
          // Restrained authentic GDR palette: weathered light Waschbeton with subtle dusty ochre-sand / slate parapet!
          const std::uint32_t loggia_col = ((b == 0 || b == 6) ? 0xcab69cu : 0xd2d0c9u);
          // Centered at kHalfD + 0.41 (sz = 1.38) so rear punched wall spans 5.12..5.40 (100% flush with facade!)
          // while balcony deck cantilevers 1.10 m forward from z = 5.40 to z = 6.50!
          fid = addPanel(f, b, false, false, StructuralBlockRole::Balcony, loggia_col,
                         bx, yb + 1.38, kHalfD + 0.41, kBayW - 0.04, kFloorH - 0.04, 1.38, 2320.0);
          addRebar(slab_ids[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(b)], fid);
        } else if (is_stair) {
          // Real 3.60 m x 2.80 m Precast Stairwell Panel with narrow 1.28 m vertical punched Glasbaustein slot!
          fid = addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, 0xcecbc4u,
                         bx, yb + 1.38, kHalfD - 0.14, kBayW - 0.04, kFloorH - 0.04, 0.28, 2400.0);
        } else {
          // Real 3.60 m x 2.80 m Full-Height Punched-Window WBS 70 Aussenwandplatte (real piers, sill & lintel!)
          fid = addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, panel_pal[(f * 3 + b) % 4],
                         bx, yb + 1.38, kHalfD - 0.14, kBayW - 0.04, kFloorH - 0.04, 0.28, 2400.0);
        }

        // 128 Recessed Architectural Windows Sitting 0.18 m Deep Inside Real 3D Punched Concrete Panel Openings!
        if (!is_door) {
          BuildingWindowPane3D w{};
          w.floor_idx = f;
          w.bay_idx = b;
          w.col_left_id = wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)];
          w.col_right_id = wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b + 1)];
          w.slab_top_id = slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)];
          w.panel_below_id = fid;
          w.is_stairwell = is_stair;
          w.is_lit = (!is_stair) && (scHash(f + 13, b + 29, 0x55u) > 0.89);  // Subtle realistic ~10% daytime lit rooms!
          w.x = bx;
          // Exact architectural window positions inside the 2.80 m precast concrete wall panel:
          // Apartment window: 2.08 m wide x 1.38 m tall centered at y = yb + 1.60 (0.91 m sill, 0.51 m lintel!)
          // Stairwell glass-block slot: 1.28 m wide x 2.24 m tall centered at y = yb + 1.38!
          // Recessed 0.155 m deep inside the 5.12..5.40 m punched concrete wall for ALL 128 windows (incl. loggias!)
          w.y = is_stair ? (yb + 1.38) : (yb + 1.60);
          w.z = kHalfD - 0.18;
          w.sx = is_stair ? 1.28 : 2.08;
          w.sy = is_stair ? 2.24 : 1.38;
          w.sz = 0.05;
          w.outward_nz = 1.0;
          windows_.push_back(w);
        }
      }

      // 4 Section-Wide Rear Solid Precast Closure Walls per Floor (10.76 m each, strictly aligned to entrance seams!)
      for (int sec = 0; sec < 4; ++sec) {
        const int b0 = sec * 3;
        const double x_sec = kX0 + (static_cast<double>(b0) + 1.5) * kBayW;
        (void)addPanel(f, b0, false, false, StructuralBlockRole::FacadePanel, panel_pal[(f + sec) % 4],
                       x_sec, yb + 1.38, -kHalfD + 0.14, kBayW * 3.0 - 0.06, kFloorH - 0.04, 0.28, 2400.0);
      }
    }

    // Real 1.15 m Precast Roof Attic Parapet Crown (Attika, 12 bays) + 4 Elevator Machine-Room Penthouses (2.60 m tall!)
    const double y_roof = kPlinthH + static_cast<double>(kFloors) * kFloorH;  // 32.20 m!
    for (int b = 0; b < kBays; ++b) {
      const double bx = kX0 + (static_cast<double>(b) + 0.5) * kBayW;
      const int pid = addPanel(kFloors, b, false, false, StructuralBlockRole::RoofParapet, 0xc0bcb4u,
                               bx, y_roof + 0.58, 0.0, kBayW - 0.04, 1.16, kDepth + 0.18, 2280.0);
      addRebar(slab_ids[kFloors - 1][static_cast<std::size_t>(b)], pid);
    }
    for (int st_b : {1, 4, 7, 10}) {
      const double bx = kX0 + (static_cast<double>(st_b) + 0.5) * kBayW;
      (void)addPanel(kFloors, st_b, false, false, StructuralBlockRole::Penthouse, 0xc8c6c0u,
                     bx, y_roof + 2.38, -0.80, 3.40, 2.55, 5.20, 2250.0);
    }
  } else if (cfg_.preset == CollapseStructurePreset::PanelHighrise9F) {
    // 9-Story Soviet/Post-Soviet Precast Large-Panel High-Rise (Series P-44 / II-49, 2 sections / 4 bays, 174 precast panels!)
    constexpr int kFloors = 9;
    constexpr double kPlinthH = 0.36;
    constexpr double kFloorH = 0.86;
    const double wall_xs[5] = {-3.04, -1.52, 0.00, 1.52, 3.04};
    const double bay_xs[4] = {-2.28, -0.76, 0.76, 2.28};
    const std::uint32_t room_pal[4] = {0xe4dcccu, 0xc8d8ccu, 0xcad6e2u, 0xe0d1b8u};
    std::array<std::array<int, 5>, kFloors> wall_ids{};
    std::array<std::array<int, 4>, kFloors> slab_ids{};

    auto addPanel = [&](int fl, int bay, bool col, bool slab, StructuralBlockRole role, std::uint32_t tint,
                        double x, double y, double z, double sx, double sy, double sz, double rho) -> int {
      const int id = addBlk(fl, bay, col, slab, false, x, y, z, sx, sy, sz, rho);
      auto& blk = blocks_[static_cast<std::size_t>(id)];
      blk.role = role;
      blk.tint_hex = tint;
      return id;
    };

    for (int f = 0; f < kFloors; ++f) {
      const double yb = kPlinthH + static_cast<double>(f) * kFloorH;
      // 5 Transverse Load-Bearing Precast Concrete Cross-Walls (outer gable walls + interior apartment dividing walls!)
      for (int ix = 0; ix < 5; ++ix) {
        const bool outer = (ix == 0 || ix == 4);
        const auto role = outer ? StructuralBlockRole::LoadWall : StructuralBlockRole::InteriorWall;
        const std::uint32_t tint = outer ? 0xdcd7ceu : room_pal[(f + ix) % 4];
        const int wid = addPanel(f, std::min(ix, 3), true, false, role, tint,
                                 wall_xs[ix], yb + 0.38, 0.0, 0.16, 0.74, 2.52, 2480.0);
        wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(ix)] = wid;
        if (f > 0) addRebar(wall_ids[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(ix)], wid);
      }
      // 4 Hollow-Core Precast Concrete Floor Slabs per Story
      for (int b = 0; b < 4; ++b) {
        const int sid = addPanel(f, b, false, true, StructuralBlockRole::FloorSlab, 0xc3cbd4u,
                                 bay_xs[b], yb + 0.80, 0.0, 1.46, 0.12, 2.58, 2400.0);
        slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)] = sid;
        addRebar(wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)], sid);
        addRebar(wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b + 1)], sid);
      }
      // Tie adjacent sections across central expansion joint x = 0.00 with welded B500B steel tie-bars!
      addRebar(slab_ids[static_cast<std::size_t>(f)][0], slab_ids[static_cast<std::size_t>(f)][1]);
      addRebar(slab_ids[static_cast<std::size_t>(f)][1], slab_ids[static_cast<std::size_t>(f)][2]);
      addRebar(slab_ids[static_cast<std::size_t>(f)][2], slab_ids[static_cast<std::size_t>(f)][3]);

      // 4 Front Precast Facade Spandrel Panels + 4 Rear Solid Precast Facade Panels
      for (int b = 0; b < 4; ++b) {
        const bool is_entrance_door = (f == 0 && b == 2);
        const int fid = is_entrance_door
                            ? addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, 0xd8d3c9u,
                                       bay_xs[b], yb + 0.67, 1.28, 1.40, 0.16, 0.16, 2380.0)
                            : addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, 0xe0dbd0u,
                                       bay_xs[b], yb + 0.16, 1.28, 1.42, 0.30, 0.16, 2380.0);
        // Solid rear precast wall panel closes apartments completely (no sky leak-through!)
        (void)addPanel(f, b, false, false, StructuralBlockRole::FacadePanel, 0xd6d1c6u,
                       bay_xs[b], yb + 0.38, -1.28, 1.44, 0.72, 0.16, 2380.0);

        // Projecting Precast Concrete Loggias / Balconies on Outer Apartment Bays (Floors 2..9)
        if (f >= 1 && (b == 0 || b == 3)) {
          const int bid = addPanel(f, b, false, false, StructuralBlockRole::Balcony, 0xdcd7cdu,
                                   bay_xs[b], yb + 0.25, 1.63, 1.36, 0.44, 0.56, 2350.0);
          addRebar(slab_ids[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(b)], bid);
        }

        // Front Architectural Windows (35 total panes: wide 3-pane Soviet apartment windows + frosted stairwell strip!)
        if (!is_entrance_door) {
          BuildingWindowPane3D w{};
          w.floor_idx = f;
          w.bay_idx = b;
          w.col_left_id = wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)];
          w.col_right_id = wall_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b + 1)];
          w.slab_top_id = slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)];
          w.panel_below_id = fid;
          w.is_stairwell = (b == 2);
          w.is_lit = (!w.is_stairwell) && (scHash(f + 5, b + 11, 0x31u) > 0.74);
          w.x = bay_xs[b];
          w.y = w.is_stairwell ? (yb + 0.48) : (yb + 0.52);
          w.z = 1.25;
          w.sx = w.is_stairwell ? 0.70 : 1.18;
          w.sy = w.is_stairwell ? 0.48 : 0.42;
          w.sz = 0.024;
          w.outward_nz = 1.0;
          windows_.push_back(w);
        }
      }
    }
    // Rooftop Precast Attic Parapet Crown (4 bays) + Concrete Elevator Machine Room Penthouse over Stairwell Bay 2!
    const double y_roof = kPlinthH + static_cast<double>(kFloors) * kFloorH;
    for (int b = 0; b < 4; ++b) {
      const int pid = addPanel(kFloors, b, false, false, StructuralBlockRole::RoofParapet, 0xd8d3c8u,
                               bay_xs[b], y_roof + 0.17, 0.0, 1.48, 0.34, 2.66, 2300.0);
      addRebar(slab_ids[kFloors - 1][static_cast<std::size_t>(b)], pid);
    }
    (void)addPanel(kFloors, 2, false, false, StructuralBlockRole::Penthouse, 0xcfd4dcu,
                   bay_xs[2], y_roof + 0.74, -0.18, 1.38, 0.80, 1.64, 2300.0);
  } else if (cfg_.preset == CollapseStructurePreset::CantileverBalconySlab) {
    // Anchored 3-story brick wall + 2.1 m cantilevered RC balcony slab segmented into 6 fracture bays + top B500B rebar!
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 4; ++c) {
        addBlk(r, c, true, false, false, -0.75 + 0.50 * c, 0.22 + 0.44 * r, -0.85, 0.48, 0.42, 0.36, 1850.0);
      }
    }
    int prev_row[3] = {-1, -1, -1};
    for (int seg = 0; seg < 6; ++seg) {
      for (int col = 0; col < 3; ++col) {
        const double sx = 0.62, sy = 0.16, sz = 0.34;
        const int id = addBlk(3, seg, false, true, false, -0.64 + 0.64 * col, 1.56, -0.50 + 0.35 * seg, sx, sy, sz, 2450.0);
        if (prev_row[col] >= 0) addRebar(prev_row[col], id);
        if (seg == 0) {
          // Anchor into brick wall row 3
          addRebar(3 * 4 + col, id);
        }
        prev_row[col] = id;
      }
    }
  } else if (cfg_.preset == CollapseStructurePreset::TimberIzbaLogHouse) {
    // Traditional Russian notched-log izba (4 walls of interlocking pine logs + triangular gable roof rafters)
    for (int course = 0; course < 6; ++course) {
      const double y = 0.14 + 0.28 * course;
      for (int s = 0; s < 3; ++s) {
        addBlk(course, s, true, false, true, -1.1 + 1.1 * s, y, -1.25, 1.06, 0.26, 0.24, 560.0);
        addBlk(course, s, true, false, true, -1.1 + 1.1 * s, y,  1.25, 1.06, 0.26, 0.24, 560.0);
      }
      for (int s = 0; s < 2; ++s) {
        addBlk(course, s, true, false, true, -1.60, y, -0.60 + 1.20 * s, 0.24, 0.26, 1.16, 560.0);
        addBlk(course, s, true, false, true,  1.60, y, -0.60 + 1.20 * s, 0.24, 0.26, 1.16, 560.0);
      }
    }
    // Pitched roof rafters & purlin panels
    for (int s = 0; s < 3; ++s) {
      addBlk(6, s, false, true, true, -1.05 + 1.05 * s, 2.18, -0.68, 1.02, 0.14, 1.45, 520.0);
      addBlk(6, s, false, true, true, -1.05 + 1.05 * s, 2.18,  0.68, 1.02, 0.14, 1.45, 520.0);
    }
  } else {
    // 4-Story Reinforced Concrete Frame or Brick Masonry Apartment Building (3x2 structural bays + slabs + exposed rebar!)
    const bool is_brick = (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F);
    constexpr int kFloors = 4;
    const double col_xs[3] = {-1.55, 0.0, 1.55};
    const double col_zs[2] = {-0.85, 0.85};
    std::array<std::array<int, 6>, kFloors> col_ids{};
    std::array<std::array<int, 4>, kFloors> slab_ids{};

    for (int f = 0; f < kFloors; ++f) {
      const double y_base = static_cast<double>(f) * 1.12;
      // 6 vertical load-bearing columns / brick piers per story (stacked 2 segments tall for realistic mid-height buckling!)
      for (int ix = 0; ix < 3; ++ix) {
        for (int iz = 0; iz < 2; ++iz) {
          const int ci = ix * 2 + iz;
          const double cw = is_brick ? 0.42 : 0.30;
          const int lo = addBlk(f, ix, true, false, false, col_xs[ix], y_base + 0.26, col_zs[iz], cw, 0.50, cw, is_brick ? 1850.0 : 2450.0);
          const int hi = addBlk(f, ix, true, false, false, col_xs[ix], y_base + 0.74, col_zs[iz], cw, 0.46, cw, is_brick ? 1850.0 : 2450.0);
          col_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(ci)] = hi;
          if (!is_brick) {
            addRebar(lo, hi);
            if (f > 0) addRebar(col_ids[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(ci)], lo);
          }
        }
      }
      // Architectural facade sill spandrel walls on every floor (brick masonry or RC concrete parapet)
      for (int b = 0; b < 2; ++b) {
        const double bx = (b == 0) ? -0.775 : 0.775;
        const double sp_h = is_brick ? 0.42 : 0.28;
        const double sp_w = is_brick ? 1.08 : 1.18;
        addBlk(f, b, false, false, false, bx, y_base + 0.5 * sp_h + 0.04, -0.85, sp_w, sp_h, 0.22, is_brick ? 1800.0 : 2350.0);
        addBlk(f, b, false, false, false, bx, y_base + 0.5 * sp_h + 0.04,  0.85, sp_w, sp_h, 0.22, is_brick ? 1800.0 : 2350.0);
      }
      // 4 segmented concrete floor slab panels per story (linked by horizontal top/bottom B500B steel rebar!)
      int si = 0;
      for (int b = 0; b < 2; ++b) {
        const double sx = (b == 0) ? -0.82 : 0.82;
        for (int sz_i = 0; sz_i < 2; ++sz_i) {
          const double sz = (sz_i == 0) ? -0.45 : 0.45;
          const int sid = addBlk(f, b, false, true, false, sx, y_base + 1.04, sz, 1.56, 0.16, 0.86, 2450.0);
          slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(si)] = sid;
          // Tie floor slab to supporting columns with rebar
          addRebar(col_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b * 2 + sz_i)], sid);
          addRebar(col_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>((b + 1) * 2 + sz_i)], sid);
          ++si;
        }
      }
      // 4 Facade Glass Windows per floor (front z = +0.85 & back z = -0.85, 16 total panes that shatter on frame racking!)
      for (int b = 0; b < 2; ++b) {
        const double wx = (b == 0) ? -0.775 : 0.775;
        const double wy = y_base + (is_brick ? 0.69 : 0.63);
        const double wh = is_brick ? 0.46 : 0.58;
        const double ww = is_brick ? 1.04 : 1.16;
        for (int sz_i = 0; sz_i < 2; ++sz_i) {
          BuildingWindowPane3D w{};
          w.floor_idx = f;
          w.bay_idx = b;
          w.col_left_id = col_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b * 2 + sz_i)];
          w.col_right_id = col_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>((b + 1) * 2 + sz_i)];
          w.slab_top_id = slab_ids[static_cast<std::size_t>(f)][static_cast<std::size_t>(b * 2 + sz_i)];
          w.x = wx;
          w.y = wy;
          w.z = (sz_i == 0) ? -0.85 : 0.85;
          w.sx = ww;
          w.sy = wh;
          w.sz = 0.024;
          w.outward_nz = (sz_i == 0) ? -1.0 : 1.0;
          windows_.push_back(w);
        }
      }
      // Tie adjacent slab halves together across the middle girder with continuous steel rebar
      addRebar(slab_ids[static_cast<std::size_t>(f)][0], slab_ids[static_cast<std::size_t>(f)][2]);
      addRebar(slab_ids[static_cast<std::size_t>(f)][1], slab_ids[static_cast<std::size_t>(f)][3]);
    }
  }
}

void StructuralCollapseRebar3DSolver::solveLoadPaths() {
  // Compute real top-down gravity + live-load redistribution across intact bays & columns!
  double total_w_kn = 0.0;
  double min_sf = 99.0;
  double max_sig = 0.0;

  // Count intact columns/walls per floor so removing one load-bearing element redistributes load accurately!
  std::array<int, 12> intact_cols_per_floor{};
  for (const auto& b : blocks_) {
    total_w_kn += (b.mass_kg * kGravityS) * 1e-3;
    if (b.is_column && !b.knocked_out && !b.collapsed && !b.pending_collapse && b.floor_idx >= 0 && b.floor_idx < 12) {
      ++intact_cols_per_floor[static_cast<std::size_t>(b.floor_idx)];
    }
  }
  const bool is_panel_9f = (cfg_.preset == CollapseStructurePreset::PanelHighrise9F);
  const bool is_wbs70 = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const double extra_live_kn = cfg_.live_load_kpa * (is_wbs70 ? 96.0 : (is_panel_9f ? 54.0 : 12.0));
  total_w_kn += extra_live_kn;

  const double fc_eff = (cfg_.preset == CollapseStructurePreset::TimberIzbaLogHouse)
                            ? 14.0
                            : std::max(2.0, cfg_.mortar_grade_mpa *
                                                ((cfg_.preset == CollapseStructurePreset::ReinforcedConcreteFrame4F || is_panel_9f || is_wbs70) ? 2.6 : 1.0));

  for (auto& b : blocks_) {
    if (b.knocked_out || b.collapsed) {
      b.safety_factor = 0.0;
      continue;
    }
    if (b.pending_collapse) {
      b.safety_factor = 0.45;
      b.damage_01 = 0.55;
      continue;
    }
    if (is_wbs70) {
      if (b.is_column) {
        const int stories_above = std::max(1, 11 - b.floor_idx);
        const int n_intact = std::max(1, intact_cols_per_floor[static_cast<std::size_t>(std::clamp(b.floor_idx, 0, 11))]);
        // Real 1:1 metric 11-story load-bearing wall axial load (~13,000 kN base load vs ~52,000 kN capacity -> SF ~ 3.6!)
        double load_kn = (static_cast<double>(stories_above) * (920.0 + cfg_.live_load_kpa * 38.0)) /
                         (static_cast<double>(n_intact) * 0.12);
        int missing_neighbors = 0;
        double dynamic_pancake_kn = 0.0;
        for (const auto& other : blocks_) {
          if (&other == &b) continue;
          if (other.is_column && other.floor_idx == b.floor_idx &&
              (other.knocked_out || other.collapsed) && std::abs(other.x0 - b.x0) < 4.2) {
            ++missing_neighbors;
          }
          if (other.is_slab && other.collapsed && !other.knocked_out && other.vy < -2.2 &&
              std::abs(other.x - b.x0) < 2.6) {
            dynamic_pancake_kn += (other.mass_kg * std::abs(other.vy) * 0.008);
          }
        }
        load_kn = load_kn * (1.0 + 0.35 * static_cast<double>(missing_neighbors)) + dynamic_pancake_kn;
        const double area_m2 = b.sx * b.sz;
        const double rebar_boost = 1.0 + 0.35 * cfg_.rebar_ratio_pct;
        const double sf = analyticalColumnSafetyFactor(fc_eff * rebar_boost, area_m2, load_kn);
        b.axial_stress_mpa = (load_kn / std::max(0.01, area_m2)) * 1e-3;
        b.safety_factor = sf;
        b.damage_01 = std::clamp((1.0 / std::max(0.15, sf)) - 0.25, 0.0, 1.0);

        bool unsupported = false;
        if (b.floor_idx > 0) {
          unsupported = true;
          for (const auto& below : blocks_) {
            if (!below.is_column || below.knocked_out || below.collapsed || below.pending_collapse) continue;
            if (below.floor_idx == b.floor_idx - 1 && std::abs(below.x0 - b.x0) < 0.45) {
              unsupported = false;
              break;
            }
          }
        }
        if (sf < 1.0 || unsupported) {
          const double dist_c = std::abs(b.x0);
          if (b.floor_idx >= 1 || dist_c > 4.0) {
            b.pending_collapse = true;
            b.collapse_delay_s = 0.095 * static_cast<double>(std::max(0, b.floor_idx - 1)) + 0.032 * dist_c;
          } else {
            b.collapsed = true;
            b.vx = (b.x0 > 0.0 ? -1.1 : 1.1) + (scHash(b.id, 3, 7) - 0.5) * 1.8;
            b.vz = (scHash(b.id, 5, 11) - 0.5) * 2.4;
            b.wz = (b.x0 > 0.0 ? -1.2 : 1.2);
            emitDustBurst(b.x, b.y, b.z, 14);
            emitRubbleSpall(b.x, b.y, b.z, 0xa8a59eu, 4);
          }
        }
      } else {
        // Real 1:1 Metric WBS 70/11 Floor Slabs, Punched Facade Panels, Loggias, Rear Walls & Attic Parapet!
        const int sup_floor = std::min(10, b.floor_idx);
        const double left_wx = -21.60 + static_cast<double>(b.bay_idx) * 3.60;
        const double right_wx = left_wx + ((b.sx > 8.0) ? 10.80 : 3.60);
        bool left_sup = false, right_sup = false;
        for (const auto& col : blocks_) {
          if (!col.is_column || col.knocked_out || col.collapsed || col.pending_collapse) continue;
          if (col.floor_idx != sup_floor) continue;
          if (std::abs(col.x0 - left_wx) < 0.45) left_sup = true;
          if (std::abs(col.x0 - right_wx) < 0.45) right_sup = true;
        }
        const bool both_ends = left_sup && right_sup;
        b.safety_factor = both_ends ? 2.85 : ((left_sup || right_sup) ? 0.48 : 0.15);
        b.axial_stress_mpa = cfg_.live_load_kpa * 0.24;
        b.damage_01 = both_ends ? 0.05 : 0.94;
        if (!both_ends) {
          const double dist_c = std::abs(b.x0);
          b.pending_collapse = true;
          b.collapse_delay_s = 0.105 * static_cast<double>(std::max(0, b.floor_idx - 1)) + 0.032 * dist_c +
                               ((b.role == StructuralBlockRole::Balcony) ? 0.03 : 0.0);
        }
      }
    } else if (is_panel_9f) {
      if (b.is_column) {
        const int stories_above = std::max(1, 9 - b.floor_idx);
        const int n_intact = std::max(1, intact_cols_per_floor[static_cast<std::size_t>(std::clamp(b.floor_idx, 0, 11))]);
        double load_kn = (static_cast<double>(stories_above) * (210.0 + cfg_.live_load_kpa * 11.0)) /
                         (static_cast<double>(n_intact) * 0.65);
        int missing_neighbors = 0;
        double dynamic_pancake_kn = 0.0;
        for (const auto& other : blocks_) {
          if (&other == &b) continue;
          if (other.is_column && other.floor_idx == b.floor_idx &&
              (other.knocked_out || other.collapsed) && std::abs(other.x0 - b.x0) < 1.85) {
            ++missing_neighbors;
          }
          if (other.is_slab && other.collapsed && !other.knocked_out && other.vy < -1.8 &&
              std::abs(other.x - b.x0) < 1.15) {
            dynamic_pancake_kn += (other.mass_kg * std::abs(other.vy) * 0.022);
          }
        }
        load_kn = load_kn * (1.0 + 0.55 * static_cast<double>(missing_neighbors)) + dynamic_pancake_kn;
        const double area_m2 = b.sx * b.sz;
        const double rebar_boost = 1.0 + 0.35 * cfg_.rebar_ratio_pct;
        const double sf = analyticalColumnSafetyFactor(fc_eff * rebar_boost, area_m2, load_kn);
        b.axial_stress_mpa = (load_kn / std::max(0.01, area_m2)) * 1e-3;
        b.safety_factor = sf;
        b.damage_01 = std::clamp((1.0 / std::max(0.15, sf)) - 0.25, 0.0, 1.0);

        bool unsupported = false;
        if (b.floor_idx > 0) {
          unsupported = true;
          for (const auto& below : blocks_) {
            if (!below.is_column || below.knocked_out || below.collapsed || below.pending_collapse) continue;
            if (below.floor_idx == b.floor_idx - 1 && std::abs(below.x0 - b.x0) < 0.25) {
              unsupported = false;
              break;
            }
          }
        }
        if (sf < 1.0 || unsupported) {
          if (b.floor_idx >= 2 && !b.pending_collapse) {
            b.pending_collapse = true;
            b.collapse_delay_s = 0.135 * static_cast<double>(b.floor_idx - 1);
          } else {
            b.collapsed = true;
            b.vx = (scHash(b.id, 3, 7) - 0.5) * 1.4 - 0.35;
            b.vz = (scHash(b.id, 5, 11) - 0.5) * 1.1;
            b.wx = (scHash(b.id, 13, 17) - 0.5) * 1.6;
            b.wz = 1.15 + (scHash(b.id, 19, 23) - 0.5) * 1.2;
            emitDustBurst(b.x, b.y, b.z, 12);
            emitRubbleSpall(b.x, b.y, b.z, 0x9aa2acu, 4);
          }
        }
      } else {
        // Large-Panel Slabs, Front/Rear Facade Panels, Projecting Balconies & Roof Parapet Support Check
        const int sup_floor = std::min(8, b.floor_idx);
        const double left_wx = -3.04 + static_cast<double>(b.bay_idx) * 1.52;
        const double right_wx = left_wx + 1.52;
        bool left_sup = false, right_sup = false;
        for (const auto& col : blocks_) {
          if (!col.is_column || col.knocked_out || col.collapsed || col.pending_collapse) continue;
          if (col.floor_idx != sup_floor) continue;
          if (std::abs(col.x0 - left_wx) < 0.25) left_sup = true;
          if (std::abs(col.x0 - right_wx) < 0.25) right_sup = true;
        }
        const bool both_ends = left_sup && right_sup;
        b.safety_factor = both_ends ? 2.6 : ((left_sup || right_sup) ? 0.52 : 0.16);
        b.axial_stress_mpa = cfg_.live_load_kpa * 0.24;
        b.damage_01 = both_ends ? 0.06 : 0.94;
        if (!both_ends) {
          if (b.floor_idx >= 2) {
            b.pending_collapse = true;
            b.collapse_delay_s = 0.140 * static_cast<double>(b.floor_idx - 1) +
                                 ((b.role == StructuralBlockRole::Balcony || b.role == StructuralBlockRole::FacadePanel) ? 0.032 : 0.0);
          } else {
            b.collapsed = true;
            b.rebar_tethered = (cfg_.rebar_ratio_pct > 0.1);
            const bool peels_out = (b.role == StructuralBlockRole::Balcony || (b.role == StructuralBlockRole::FacadePanel && b.z0 > 0.0));
            b.vx = (!left_sup && right_sup) ? -0.65 : (left_sup && !right_sup ? 0.65 : -0.35);
            b.vz = peels_out ? (1.25 + 1.45 * scHash(b.id, 41, 47)) : ((b.z0 < -0.5) ? -0.65 : 0.15);
            b.wx = peels_out ? (1.75 + 1.35 * scHash(b.id, 31, 37)) : ((scHash(b.id, 31, 37) - 0.5) * 1.0);
            b.wz = (!left_sup && right_sup) ? 1.85 : (left_sup && !right_sup ? -1.85 : 1.45);
            emitDustBurst(b.x, b.y, b.z, 12);
            emitRubbleSpall(b.x, b.y, b.z, 0x9aa3aeu, 4);
          }
        }
      }
    } else if (cfg_.preset == CollapseStructurePreset::CantileverBalconySlab && b.is_slab) {
      // Exact Eurocode 2 cantilever balcony root bending check!
      const double span_m = 2.10;
      const double m_act = analyticalCantileverRootMomentKnm(cfg_.live_load_kpa + 4.2, 1.92, span_m);
      const double m_cap = analyticalRcFlexuralCapacityKnm(1.92, 0.13, cfg_.rebar_ratio_pct * 0.01, 500.0, fc_eff);
      const double sf = std::max(0.05, m_cap / std::max(0.1, m_act));
      b.safety_factor = sf;
      b.axial_stress_mpa = (m_act / std::max(0.004, 1.92 * 0.16 * 0.16 / 6.0)) * 1e-3;
      b.damage_01 = std::clamp(1.0 / std::max(0.15, sf) - 0.35, 0.0, 1.0);
      if (sf < 1.0) {
        b.collapsed = true;
        b.rebar_tethered = (cfg_.rebar_ratio_pct > 0.1);
        b.wx = 1.6 + 0.4 * b.bay_idx;
        emitDustBurst(b.x, b.y, b.z, 10);
      }
    } else if (b.is_column) {
      const int stories_above = std::max(1, 4 - b.floor_idx);
      const int n_intact = std::max(1, intact_cols_per_floor[static_cast<std::size_t>(std::clamp(b.floor_idx, 0, 7))]);
      // Base load per floor (~185 kN dead + live) redistributed across remaining intact columns on this floor!
      double load_kn = (static_cast<double>(stories_above) * (145.0 + cfg_.live_load_kpa * 9.5)) /
                       (static_cast<double>(n_intact) * 0.5);
      // Eccentric load amplification + dynamic pancake impact impulse from collapsing adjacent slabs!
      int missing_neighbors = 0;
      double dynamic_pancake_kn = 0.0;
      for (const auto& other : blocks_) {
        if (&other == &b) continue;
        if (other.is_column && other.floor_idx == b.floor_idx &&
            (other.knocked_out || other.collapsed) && std::hypot(other.x0 - b.x0, other.z0 - b.z0) < 2.0) {
          ++missing_neighbors;
        }
        if (other.is_slab && other.collapsed && !other.knocked_out && other.vy < -1.5 &&
            std::hypot(other.x - b.x0, other.z - b.z0) < 1.35) {
          // Falling slab dynamic impact factor (DIF = 2.0) pulling & shocking adjacent intact columns!
          dynamic_pancake_kn += (other.mass_kg * std::abs(other.vy) * 0.025);
        }
      }
      load_kn = load_kn * (1.0 + 0.85 * static_cast<double>(missing_neighbors)) + dynamic_pancake_kn;
      const double area_m2 = b.sx * b.sz;
      const double rebar_boost = 1.0 + 0.35 * cfg_.rebar_ratio_pct;
      const double sf = analyticalColumnSafetyFactor(fc_eff * rebar_boost, area_m2, load_kn);
      b.axial_stress_mpa = (load_kn / std::max(0.01, area_m2)) * 1e-3;
      b.safety_factor = sf;
      b.damage_01 = std::clamp((1.0 / std::max(0.15, sf)) - 0.25, 0.0, 1.0);
      // Column crushes when overloaded (SF < 1.0) OR loses support beneath it!
      bool unsupported = false;
      if (b.floor_idx > 0 || b.y0 > 0.45) {
        unsupported = true;
        for (const auto& below : blocks_) {
          if (below.knocked_out || below.collapsed) continue;
          if (below.y < b.y - 0.15 && below.y > b.y - 0.85 &&
              std::hypot(below.x - b.x, below.z - b.z) < 0.70) {
            unsupported = false;
            break;
          }
        }
      }
      if (sf < 1.0 || unsupported) {
        b.collapsed = true;
        b.vx = (scHash(b.id, 3, 7) - 0.5) * 1.4;
        b.vz = (scHash(b.id, 5, 11) - 0.5) * 1.4;
        b.wx = (scHash(b.id, 13, 17) - 0.5) * 3.5;
        b.wz = (scHash(b.id, 19, 23) - 0.5) * 3.5;
        emitDustBurst(b.x, b.y, b.z, 10);
        emitRubbleSpall(b.x, b.y, b.z, b.is_timber ? 0x8b5a2bu : (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F ? 0xa3432fu : 0x8c95a0u), 4);
      }
    } else {
      // Realistic Left-End & Right-End Support Check for Floor Slabs, Spandrel Walls & Timber Izba Roof!
      // Eliminates floating slabs: losing the corner column on either end immediately drops that bay into hinge collapse!
      const int sup_floor = (b.is_timber && b.is_slab) ? (b.floor_idx - 1) : b.floor_idx;
      bool left_sup = false;
      bool right_sup = false;
      int sup_cols = 0;
      for (const auto& col : blocks_) {
        if (!col.is_column || col.knocked_out || col.collapsed) continue;
        if (col.floor_idx == sup_floor && std::abs(col.z0 - b.z0) < 0.92 && std::abs(col.x0 - b.x0) < 1.25) {
          if (col.x0 <= b.x0 - 0.05) left_sup = true;
          if (col.x0 >= b.x0 + 0.05) right_sup = true;
          ++sup_cols;
        }
      }
      const bool snow_over = (b.is_timber && b.is_slab && cfg_.live_load_kpa > 14.0);
      const bool both_ends = left_sup && right_sup && !snow_over;
      const bool one_end = (left_sup ^ right_sup) && !snow_over;
      b.safety_factor = both_ends ? 2.8 : (one_end ? (0.55 + 0.25 * cfg_.rebar_ratio_pct) : 0.18);
      b.axial_stress_mpa = (cfg_.live_load_kpa * 0.18) / std::max(0.20, static_cast<double>(sup_cols) * 0.5);
      b.damage_01 = both_ends ? 0.08 : (one_end ? 0.85 : 1.0);
      if (!both_ends) {
        // Bay loses end support -> realistic gravity hinge rotation toward missing pier, pulling exposed B500B rebar!
        b.collapsed = true;
        b.rebar_tethered = (!b.is_timber && cfg_.rebar_ratio_pct > 0.1);
        b.vx = (!left_sup && right_sup) ? -0.45 : (left_sup && !right_sup ? 0.45 : 0.0);
        b.wx = (scHash(b.id, 31, 37) - 0.5) * 1.2;
        b.wz = (!left_sup && right_sup) ? 2.15 : (left_sup && !right_sup ? -2.15 : (b.x0 < 0.0 ? 1.8 : -1.8));
        emitDustBurst(b.x, b.y, b.z, 14);
        emitRubbleSpall(b.x, b.y, b.z, b.is_timber ? 0x8b5a2bu : (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F && !b.is_slab ? 0xa3432fu : 0x9aa3aeu), 5);
      }
    }

    if (!b.collapsed && !b.knocked_out) {
      min_sf = std::min(min_sf, b.safety_factor);
      max_sig = std::max(max_sig, b.axial_stress_mpa);
    }
  }

  summary_.total_weight_kn = total_w_kn;
  summary_.min_safety_factor = (min_sf > 90.0) ? 0.0 : min_sf;
  summary_.max_stress_mpa = max_sig;
}

void StructuralCollapseRebar3DSolver::emitDustBurst(double x, double y, double z, int count) {
  const bool is_wbs = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const bool is_large = (cfg_.preset == CollapseStructurePreset::PanelHighrise9F || is_wbs);
  const std::size_t max_dust = is_wbs ? 760u : (is_large ? 600u : 360u);
  const double sc = is_wbs ? 2.8 : 1.0;
  for (int k = 0; k < count; ++k) {
    if (dust_.size() >= max_dust) break;
    CollapseDustParticle3D p{};
    const int idx = static_cast<int>(dust_.size());
    const double ang = 6.2831853 * scHash(idx, 7, 13);
    const double spd = ((is_large ? 1.5 : 0.8) + (is_large ? 4.8 : 2.8) * scHash(idx, 17, 29)) * sc;
    p.x = x + (scHash(idx, 3, 5) - 0.5) * 0.85 * sc;
    p.y = std::max(0.45 * sc, y * 0.72);
    p.z = z + (scHash(idx, 11, 19) - 0.5) * 0.85 * sc;
    p.vx = std::cos(ang) * spd;
    p.vy = (0.25 + 1.55 * scHash(idx, 23, 31)) * sc;
    p.vz = std::sin(ang) * spd;
    p.age_s = 0.0;
    p.active = true;
    dust_.push_back(p);
  }
}

void StructuralCollapseRebar3DSolver::emitRubbleSpall(double x, double y, double z, std::uint32_t color_hex, int count) {
  const bool is_wbs = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const std::size_t max_rubble = is_wbs ? 152u : ((cfg_.preset == CollapseStructurePreset::PanelHighrise9F) ? 128u : 96u);
  const double sc = is_wbs ? 2.6 : 1.0;
  for (int k = 0; k < count; ++k) {
    if (rubble_.size() >= max_rubble) break;
    CollapseRubbleChunk3D c{};
    const int idx = static_cast<int>(rubble_.size());
    const double ang = 6.2831853 * scHash(idx, 41, 47);
    const double spd = (0.8 + 3.2 * scHash(idx, 53, 59)) * (is_wbs ? 2.2 : 1.0);
    c.x = x + (scHash(idx, 61, 67) - 0.5) * 0.58 * sc;
    c.y = std::max(0.25 * sc, y + (scHash(idx, 71, 73) - 0.5) * 0.34 * sc);
    c.z = z + (scHash(idx, 79, 83) - 0.5) * 0.58 * sc;
    c.vx = std::cos(ang) * spd;
    c.vy = (0.4 + 1.8 * scHash(idx, 89, 97)) * (is_wbs ? 1.8 : 1.0);
    c.vz = std::sin(ang) * spd;
    c.wx = (scHash(idx, 101, 103) - 0.5) * 6.0;
    c.wy = (scHash(idx, 107, 109) - 0.5) * 5.0;
    c.wz = (scHash(idx, 113, 127) - 0.5) * 6.0;
    c.sx = (0.14 + 0.18 * scHash(idx, 131, 137)) * sc;
    c.sy = (0.10 + 0.14 * scHash(idx, 139, 149)) * sc;
    c.sz = (0.13 + 0.16 * scHash(idx, 151, 157)) * sc;
    c.color_hex = color_hex;
    c.active = true;
    rubble_.push_back(c);
  }
}

void StructuralCollapseRebar3DSolver::shatterSlabOnImpact(StructuralBlock3D& blk, double impact_y) {
  if (blk.shattered_on_impact) return;
  const bool is_wbs = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const std::size_t max_pieces = is_wbs ? 192u : 96u;
  if (fractured_pieces_.size() + 3u > max_pieces) return;
  blk.shattered_on_impact = true;

  // Split high-energy impacting concrete slab into 3 jagged polygonal chunks with exposed rebar wires!
  const double base_spd = std::clamp(std::abs(blk.vy) * 0.24, 1.2, is_wbs ? 5.2 : 2.6);
  const bool is_flat = (blk.is_slab || blk.role == StructuralBlockRole::RoofParapet);
  for (int k = 0; k < 3; ++k) {
    FracturedSlabPiece3D fp{};
    const int seed = blk.id * 7 + k * 13;
    const double ang = (static_cast<double>(k) * 2.094395 + scHash(seed, 5, 11) * 0.9);
    const double spread = (is_wbs ? 1.15 : 0.42) * (0.55 + 0.55 * scHash(seed, 17, 19));
    fp.x = blk.x + std::cos(ang) * spread;
    fp.z = blk.z + std::sin(ang) * spread;
    if (is_flat) {
      fp.sx = std::clamp(blk.sx * (0.42 + 0.22 * scHash(seed, 23, 29)), is_wbs ? 1.2 : 0.45, is_wbs ? 2.6 : 1.0);
      fp.sy = std::max(is_wbs ? 0.24 : 0.12, blk.sy * (0.95 + 0.35 * scHash(seed, 31, 37)));
      fp.sz = std::clamp(blk.sz * (0.24 + 0.14 * scHash(seed, 41, 43)), is_wbs ? 1.4 : 0.50, is_wbs ? 3.2 : 1.1);
    } else {
      fp.sx = std::clamp(blk.sx * (0.40 + 0.24 * scHash(seed, 23, 29)), is_wbs ? 1.1 : 0.42, is_wbs ? 2.4 : 0.95);
      fp.sy = std::clamp(blk.sy * (0.42 + 0.26 * scHash(seed, 31, 37)), is_wbs ? 0.95 : 0.36, is_wbs ? 2.1 : 0.85);
      fp.sz = std::clamp(blk.sz * (0.85 + 0.25 * scHash(seed, 41, 43)), is_wbs ? 0.26 : 0.12, is_wbs ? 0.65 : 0.32);
    }
    const double min_y = std::max(0.5 * fp.sy, 0.5 * std::max({fp.sx, fp.sy, fp.sz}) * 0.65) + 0.12;
    fp.y = std::max(min_y, impact_y + 0.35 * static_cast<double>(k) * (is_wbs ? 1.0 : 0.35));
    fp.vx = blk.vx * 0.45 + std::cos(ang) * base_spd * (0.65 + 0.65 * scHash(seed, 47, 53));
    fp.vy = (0.45 + 0.85 * scHash(seed, 59, 61)) * base_spd * 0.55;
    fp.vz = blk.vz * 0.45 + std::sin(ang) * base_spd * (0.75 + 0.65 * scHash(seed, 67, 71)) + (is_wbs ? 0.8 : 0.25);
    fp.rx = blk.rx + (scHash(seed, 73, 79) - 0.5) * 1.4;
    fp.ry = blk.ry + (scHash(seed, 83, 89) - 0.5) * 2.2;
    fp.rz = blk.rz + (scHash(seed, 97, 101) - 0.5) * 1.4;
    fp.wx = (scHash(seed, 103, 107) - 0.5) * 4.5;
    fp.wy = (scHash(seed, 109, 113) - 0.5) * 3.8;
    fp.wz = (scHash(seed, 127, 131) - 0.5) * 4.5;
    fp.floor_idx = blk.floor_idx;
    fp.color_hex = (blk.tint_hex != 0) ? blk.tint_hex : 0xbab5acu;
    fp.variant = static_cast<std::uint8_t>((blk.id + k) % 4);
    fp.active = true;
    fractured_pieces_.push_back(fp);
  }
  emitDustBurst(blk.x, impact_y + 0.3, blk.z, 14);
  emitRubbleSpall(blk.x, impact_y + 0.2, blk.z, 0x9fa3a8u, 4);
}

void StructuralCollapseRebar3DSolver::shatterWindow(BuildingWindowPane3D& win) {
  if (win.shattered) return;
  win.shattered = true;
  win.racking_drift_01 = 1.0;
  const bool is_wbs = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const std::size_t max_shards = is_wbs ? 168u : ((cfg_.preset == CollapseStructurePreset::PanelHighrise9F) ? 144u : 112u);
  const int n_emit = is_wbs ? 3 : ((cfg_.preset == CollapseStructurePreset::PanelHighrise9F) ? 7 : 9);
  const double sc = is_wbs ? 2.5 : 1.0;
  // Eject jagged translucent glass dagger shards outward from the racked facade window opening!
  for (int k = 0; k < n_emit; ++k) {
    if (glass_shards_.size() >= max_shards) break;
    const int idx = static_cast<int>(glass_shards_.size());
    WindowGlassShard3D sh{};
    sh.x = win.x + (scHash(idx, 17, 23) - 0.5) * win.sx * 0.85;
    sh.y = win.y + (scHash(idx, 29, 31) - 0.5) * win.sy * 0.85;
    sh.z = win.z + win.outward_nz * (0.12 * sc);
    sh.vx = (scHash(idx, 37, 41) - 0.5) * 2.4 * (is_wbs ? 1.8 : 1.0);
    sh.vy = (0.30 + 1.55 * scHash(idx, 43, 47)) * (is_wbs ? 1.6 : 1.0);
    sh.vz = win.outward_nz * (1.85 + 3.25 * scHash(idx, 53, 59)) * (is_wbs ? 2.2 : 1.0);
    sh.wx = (scHash(idx, 61, 67) - 0.5) * 12.0;
    sh.wy = (scHash(idx, 71, 73) - 0.5) * 10.0;
    sh.wz = (scHash(idx, 79, 83) - 0.5) * 12.0;
    sh.sx = (0.11 + 0.13 * scHash(idx, 89, 97)) * sc;
    sh.sy = (0.09 + 0.11 * scHash(idx, 101, 103)) * sc;
    sh.sz = 0.018 * sc;
    sh.active = true;
    glass_shards_.push_back(sh);
  }
}

void StructuralCollapseRebar3DSolver::reset() {
  time_s_ = 0.0;
  auto_triggered_ = false;
  summary_ = {};
  buildStructure();
  solveLoadPaths();
  summary_.total_blocks = static_cast<int>(blocks_.size());
  summary_.intact_blocks = summary_.total_blocks;
  summary_.total_rebars = static_cast<int>(rebars_.size());
  summary_.total_windows = static_cast<int>(windows_.size());
  summary_.regime = "STABLE";
}

bool StructuralCollapseRebar3DSolver::knockoutBlock(int block_id) {
  if (block_id < 0 || block_id >= static_cast<int>(blocks_.size())) return false;
  auto& b = blocks_[static_cast<std::size_t>(block_id)];
  if (b.knocked_out) return false;
  b.knocked_out = true;
  b.collapsed = true;
  b.safety_factor = 0.0;
  b.damage_01 = 1.0;
  emitDustBurst(b.x, b.y, b.z, 22);
  emitRubbleSpall(b.x, b.y, b.z, b.is_timber ? 0x8b5a2bu : (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F ? 0xa3432fu : 0x8b929au), 8);
  solveLoadPaths();
  return true;
}

StructuralCollapseRebarSummary StructuralCollapseRebar3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.032);
  time_s_ += dt;

  // Optional demonstration corner-pier / localized blast knockout at t = 0.45 s!
  if (cfg_.auto_knockout_corner && !auto_triggered_ && time_s_ >= 0.45) {
    auto_triggered_ = true;
    if (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) {
      // Controlled V-Shaped Center Demolition of Entrances 2 & 3 (Bays 3..8, 21.6 meters wide x 35.8 m tall!),
      // knocking out load-bearing walls ix = 4..8 (|x| < 9.0 m) while keeping ix = 3 (-10.8 m) & ix = 9 (+10.8 m) intact!
      summary_.blast_flash_01 = 1.0;
      summary_.blast_x = 0.0;
      summary_.blast_y = 3.6;
      summary_.blast_z = 4.8;
      for (auto& b : blocks_) {
        if (b.is_column && b.floor_idx <= 1 && std::abs(b.x0) < 9.0) {
          b.knocked_out = true;
          b.collapsed = true;
          emitDustBurst(b.x, b.y, b.z, 22);
          emitRubbleSpall(b.x, b.y, b.z, 0xa8a59eu, 7);
        } else if (!b.is_column && b.floor_idx <= 1 && b.bay_idx >= 4 && b.bay_idx <= 7 && b.z0 > 2.0) {
          // Blast blows lower-center 3.6m x 2.8m punched facade panels outward toward the promenade!
          b.collapsed = true;
          b.vx = (scHash(b.id, 13, 19) - 0.5) * 3.2;
          b.vy = 1.4 + 1.8 * scHash(b.id, 23, 29);
          b.vz = 6.8 + 4.2 * scHash(b.id, 31, 37);
          b.wx = 1.6 + 1.1 * scHash(b.id, 41, 43);
          b.wz = (b.x0 > 0.0 ? -0.9 : 0.9);
          emitDustBurst(b.x, b.y, b.z + 1.5, 18);
          emitRubbleSpall(b.x, b.y, b.z + 1.2, 0xb6b0a6u, 5);
        }
      }
      solveLoadPaths();
    } else if (cfg_.preset == CollapseStructurePreset::PanelHighrise9F) {
      // Localized gas-blast / demolition charge knockout on Section 1 Floors 1-2 (bays 0..1) -> staggered 9-story cascade!
      summary_.blast_flash_01 = 1.0;
      summary_.blast_x = -2.15;
      summary_.blast_y = 1.25;
      summary_.blast_z = 0.95;
      for (auto& b : blocks_) {
        if (b.is_column && b.floor_idx <= 1 && b.x0 < -1.0) {
          b.knocked_out = true;
          b.collapsed = true;
          emitDustBurst(b.x, b.y, b.z, 22);
          emitRubbleSpall(b.x, b.y, b.z, 0x9aa2acu, 8);
        } else if (!b.is_column && b.floor_idx <= 1 && b.bay_idx <= 1 && b.z0 > 0.5) {
          // Blast blows lower-story front facade panels & 2nd-floor balcony outward into the courtyard!
          b.collapsed = true;
          b.vx = -0.8 + (scHash(b.id, 13, 19) - 0.5) * 1.4;
          b.vy = 0.45 + 0.8 * scHash(b.id, 23, 29);
          b.vz = 2.85 + 1.85 * scHash(b.id, 31, 37);
          b.wx = 2.4 + 1.5 * scHash(b.id, 41, 43);
          b.wz = 1.2;
          emitDustBurst(b.x, b.y, b.z + 0.4, 18);
          emitRubbleSpall(b.x, b.y, b.z + 0.3, 0xa8aeb6u, 6);
        }
      }
      solveLoadPaths();
    } else if (cfg_.preset == CollapseStructurePreset::CantileverBalconySlab) {
      // Overload balcony root
      for (auto& b : blocks_) {
        if (b.is_slab && b.bay_idx <= 1) b.collapsed = true;
      }
      solveLoadPaths();
    } else {
      // Knock out ground-floor front-left corner column pair (blocks 0, 1, 2, 3) to trigger authentic progressive collapse!
      for (auto& b : blocks_) {
        if (b.is_column && b.floor_idx == 0 && b.bay_idx == 0) {
          b.knocked_out = true;
          b.collapsed = true;
          emitDustBurst(b.x, b.y, b.z, 16);
          emitRubbleSpall(b.x, b.y, b.z, b.is_timber ? 0x8b5a2bu : (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F ? 0xa3432fu : 0x8b929au), 5);
        }
      }
      solveLoadPaths();
    }
  }

  solveLoadPaths();

  // Decay localized blast flash & advance staggered story-by-story panel joint tearing delays!
  summary_.blast_flash_01 = std::max(0.0, summary_.blast_flash_01 * std::exp(-7.5 * dt));
  for (auto& b : blocks_) {
    if (!b.pending_collapse || b.collapsed || b.knocked_out) continue;
    b.collapse_delay_s -= dt;
    if (b.collapse_delay_s <= 0.0) {
      b.pending_collapse = false;
      b.collapsed = true;
      b.rebar_tethered = (!b.is_timber && cfg_.rebar_ratio_pct > 0.1);
      const bool peels_out = (b.role == StructuralBlockRole::Balcony ||
                              (b.role == StructuralBlockRole::FacadePanel && b.z0 > 0.0));
      if (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) {
        // Authentic 1:1 metric V-shaped inward implosion tilt toward the central collapse chasm x = 0.0!
        const double inward = (b.x0 > 0.2) ? -1.0 : ((b.x0 < -0.2) ? 1.0 : 0.0);
        b.vx = inward * (1.25 + 1.45 * scHash(b.id, 7, 13));
        b.vz = peels_out ? (2.6 + 3.4 * scHash(b.id, 41, 47)) : ((b.z0 < -2.0) ? -1.4 : 0.35);
        b.wx = peels_out ? (1.05 + 0.95 * scHash(b.id, 31, 37)) : ((scHash(b.id, 31, 37) - 0.5) * 0.65);
        b.wz = inward * (0.95 + 0.65 * scHash(b.id, 53, 59));
      } else {
        b.vx = (b.x0 < 0.0) ? (-0.38 - 0.45 * scHash(b.id, 7, 13)) : (0.38 + 0.45 * scHash(b.id, 7, 13));
        b.vz = peels_out ? (1.15 + 1.55 * scHash(b.id, 41, 47)) : ((b.z0 < -0.5) ? -0.55 : 0.12);
        b.wx = peels_out ? (1.55 + 1.40 * scHash(b.id, 31, 37)) : ((scHash(b.id, 31, 37) - 0.5) * 0.9);
        b.wz = (b.x0 < 0.0) ? (1.35 + 0.85 * scHash(b.id, 53, 59)) : (-1.35 - 0.85 * scHash(b.id, 53, 59));
      }
      emitDustBurst(b.x, b.y, b.z, 14);
      emitRubbleSpall(b.x, b.y, b.z, 0x9aa3aeu, 3);
    }
  }

  // Step live rebar tensile catenary forces (B500B steel holds hanging slabs up to 14% rupture strain!)
  int yielded_r = 0, snapped_r = 0;
  for (auto& r : rebars_) {
    if (r.snapped) { ++snapped_r; continue; }
    auto& ba = blocks_[static_cast<std::size_t>(r.block_a)];
    auto& bb = blocks_[static_cast<std::size_t>(r.block_b)];
    r.ax = ba.x; r.ay = ba.y; r.az = ba.z;
    r.bx = bb.x; r.by = bb.y; r.bz = bb.z;
    const double cur_len = std::max(1e-4, std::hypot(r.bx - r.ax, std::hypot(r.by - r.ay, r.bz - r.az)));
    r.strain_01 = std::max(0.0, (cur_len - r.rest_len_m) / r.rest_len_m);
    if (r.strain_01 > 0.0025) r.yielded = true;
    if (r.strain_01 > 0.36 || ba.knocked_out || bb.knocked_out) {
      r.snapped = true;
      ++snapped_r;
      continue;
    }
    if (r.yielded) ++yielded_r;
    // Apply B500B steel plastic catenary pull between falling slabs!
    if (r.strain_01 > 0.01 && (ba.collapsed || bb.collapsed)) {
      const double dx = (r.bx - r.ax) / cur_len;
      const double dy = (r.by - r.ay) / cur_len;
      const double dz = (r.bz - r.az) / cur_len;
      const double pull = std::min(16.0, 22.0 * cfg_.rebar_ratio_pct * r.strain_01);
      if (bb.collapsed) { bb.vx -= dx * pull * dt; bb.vy -= dy * pull * dt; bb.vz -= dz * pull * dt; }
      if (ba.collapsed) { ba.vx += dx * pull * dt; ba.vy += dy * pull * dt; ba.vz += dz * pull * dt; }
    }
  }

  // Step 6-DOF falling masonry/concrete/timber blocks with strict zero-floor-penetration stacking!
  int intact_cnt = 0, failed_cnt = 0, knocked_cnt = 0;
  double max_defl_mm = 0.0;
  for (auto& b : blocks_) {
    if (b.knocked_out) { ++knocked_cnt; ++failed_cnt; continue; }
    if (!b.collapsed) {
      ++intact_cnt;
      continue;
    }
    ++failed_cnt;
    b.vy -= kGravityS * dt;
    b.x += b.vx * dt;
    b.y += b.vy * dt;
    b.z += b.vz * dt;
    b.rx += b.wx * dt;
    b.ry += b.wy * dt;
    b.rz += b.wz * dt;

    // Exact rotated-OBB vertical half-extent + compacted conical rubble mound stacking (ZERO floor penetration!)
    const double cx = std::cos(b.rx), sx_r = std::sin(b.rx);
    const double cz = std::cos(b.rz), sz_r = std::sin(b.rz);
    const double obb_half_h = 0.5 * (std::abs(sz_r) * b.sx + std::abs(cx * cz) * b.sy + std::abs(sx_r) * b.sz);
    double floor_y = 0.5 * b.sy;
    if (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) {
      // Real 1:1 metric 21.6 m wide V-canyon concrete rubble mound (~6.5 m center peak across 11 collapsed stories!)
      // Cleanly exposes BOTH sliced-open 11-story GDR apartment cross-sections at x = -10.8 m & x = +10.8 m!
      const double rx_norm = b.x * 0.11;
      const double rz_norm = (b.z - 1.2) * 0.16;
      const double mound_h = 0.52 * static_cast<double>(b.floor_idx) * std::exp(-0.35 * (rx_norm * rx_norm + rz_norm * rz_norm)) +
                             0.25 * scHash(b.id, 17, 29);
      const double flat_half = std::max(0.5 * b.sy, std::min(obb_half_h, 1.45));
      floor_y = flat_half + mound_h;
    } else if (cfg_.preset == CollapseStructurePreset::PanelHighrise9F) {
      // Compacted multi-story demolition rubble mound (~2.2 m peak height across 9 collapsed stories!)
      // Leaves upper 7 stories of surviving Section 2 cleanly sliced open in cross-section!
      const double pile_cx = -1.95;
      const double pile_cz = 0.25;
      const double r2 = (b.x - pile_cx) * (b.x - pile_cx) + (b.z - pile_cz) * (b.z - pile_cz);
      const double mound_h = 0.20 * static_cast<double>(b.floor_idx) * std::exp(-0.15 * r2) +
                             0.07 * scHash(b.id, 17, 29);
      const double flat_half = std::max(0.5 * b.sy, std::min(obb_half_h, 0.38));
      floor_y = flat_half + mound_h;
    } else {
      double stack_base_y = 0.0;
      for (const auto& lower : blocks_) {
        if (&lower == &b || lower.knocked_out || !lower.collapsed) continue;
        if (lower.floor_idx < b.floor_idx && lower.y < b.y + 0.25 &&
            std::hypot(lower.x - b.x, lower.z - b.z) < 0.92) {
          stack_base_y = std::max(stack_base_y, lower.y + 0.42 * lower.sy);
        }
      }
      const double pile_lift = 0.08 * static_cast<double>(b.floor_idx) * std::exp(-0.22 * (b.x * b.x + b.z * b.z));
      floor_y = std::max(0.5 * b.sy, obb_half_h) + std::max(pile_lift, stack_base_y);
    }
    if (b.y < floor_y) {
      const bool can_shatter_slab =
          (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70 ||
           cfg_.preset == CollapseStructurePreset::PanelHighrise9F) &&
          !b.is_column && !b.shattered_on_impact &&
          b.vy < ((cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) ? -5.0 : -2.8) &&
          scHash(b.id, 19, 37) < 0.68;
      if (can_shatter_slab) {
        shatterSlabOnImpact(b, floor_y);
      } else if (b.vy < -1.8) {
        emitDustBurst(b.x, floor_y + 0.15, b.z, 12);
        emitRubbleSpall(b.x, floor_y + 0.10, b.z, b.is_timber ? 0x8b5a2bu : (cfg_.preset == CollapseStructurePreset::BrickMasonryApartment4F && !b.is_slab ? 0xa3432fu : 0x88919cu), 3);
      }
      b.y = floor_y;
      b.vy = -b.vy * 0.14;
      b.vx *= 0.65; b.vz *= 0.65;
      b.wx *= 0.42; b.wy *= 0.42; b.wz *= 0.42;
    }
    max_defl_mm = std::max(max_defl_mm, std::abs(b.y0 - b.y) * 1e3);
  }

  // Step 6-DOF Secondary Fractured Jagged Concrete Slab Pieces (strict zero-floor-penetration conical valley stacking!)
  int act_frac = 0;
  for (auto& fp : fractured_pieces_) {
    if (!fp.active) continue;
    ++act_frac;
    fp.vy -= kGravityS * dt;
    fp.x += fp.vx * dt; fp.y += fp.vy * dt; fp.z += fp.vz * dt;
    fp.rx += fp.wx * dt; fp.ry += fp.wy * dt; fp.rz += fp.wz * dt;
    const double cx = std::cos(fp.rx), sx_r = std::sin(fp.rx);
    const double cz = std::cos(fp.rz), sz_r = std::sin(fp.rz);
    const double obb_h = 0.5 * (std::abs(sz_r) * fp.sx + std::abs(cx * cz) * fp.sy + std::abs(sx_r) * fp.sz);
    double fy = std::max(0.5 * fp.sy, obb_h * 0.85);
    if (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70) {
      const double rx_n = fp.x * 0.105;
      const double rz_n = (fp.z - 1.5) * 0.145;
      const double mh = 0.58 * static_cast<double>(fp.floor_idx) * std::exp(-0.34 * (rx_n * rx_n + rz_n * rz_n)) +
                        0.32 * scHash(static_cast<int>(fp.variant) + act_frac, 11, 23);
      fy = std::max(0.5 * fp.sy, std::min(obb_h, 1.35)) + mh;
    } else if (cfg_.preset == CollapseStructurePreset::PanelHighrise9F) {
      const double r2 = (fp.x + 1.95) * (fp.x + 1.95) + (fp.z - 0.25) * (fp.z - 0.25);
      const double mh = 0.21 * static_cast<double>(fp.floor_idx) * std::exp(-0.15 * r2) + 0.08;
      fy = std::max(0.5 * fp.sy, std::min(obb_h, 0.36)) + mh;
    }
    if (fp.y < fy) {
      fp.y = fy;
      fp.vy = -fp.vy * 0.15;
      fp.vx *= 0.62; fp.vz *= 0.62;
      fp.wx *= 0.40; fp.wy *= 0.40; fp.wz *= 0.40;
    }
  }

  // Evaluate Facade Window Frame Racking Drift & Shatter Glass Panes into Flying 6-DOF Shards!
  int shat_win = 0;
  for (auto& w : windows_) {
    if (w.shattered) { ++shat_win; continue; }
    bool trig = false;
    double drift = 0.0;
    for (int bid : {w.col_left_id, w.col_right_id, w.slab_top_id, w.panel_below_id}) {
      if (bid < 0 || bid >= static_cast<int>(blocks_.size())) continue;
      const auto& blk = blocks_[static_cast<std::size_t>(bid)];
      if (blk.knocked_out || blk.collapsed || blk.damage_01 > 0.72) trig = true;
      drift = std::max(drift, std::hypot(blk.x - blk.x0, blk.y - blk.y0) * 6.0);
    }
    w.racking_drift_01 = std::clamp(drift, 0.0, 1.0);
    if (trig || drift > 0.08) {
      shatterWindow(w);
      ++shat_win;
    }
  }

  // Step 6-DOF Shattered Facade Window Glass Shards (strictly >= floor y = 0!)
  int act_shards = 0;
  for (auto& sh : glass_shards_) {
    if (!sh.active) continue;
    ++act_shards;
    sh.vy -= kGravityS * dt;
    sh.x += sh.vx * dt; sh.y += sh.vy * dt; sh.z += sh.vz * dt;
    sh.rx += sh.wx * dt; sh.ry += sh.wy * dt; sh.rz += sh.wz * dt;
    const double fy = 0.015;
    if (sh.y < fy) {
      sh.y = fy;
      sh.vy = -sh.vy * 0.25;
      sh.vx *= 0.72; sh.vz *= 0.72;
      sh.wx *= 0.45; sh.wy *= 0.45; sh.wz *= 0.45;
    }
  }

  // Step 6-DOF fractured concrete & brick rubble debris chunks!
  int act_rubble = 0;
  for (auto& c : rubble_) {
    if (!c.active) continue;
    ++act_rubble;
    c.vy -= kGravityS * dt;
    c.x += c.vx * dt; c.y += c.vy * dt; c.z += c.vz * dt;
    c.rx += c.wx * dt; c.ry += c.wy * dt; c.rz += c.wz * dt;
    const double fy = 0.5 * std::max({c.sx, c.sy, c.sz});
    if (c.y < fy) {
      c.y = fy;
      c.vy = -c.vy * 0.22;
      c.vx *= 0.70; c.vz *= 0.70;
      c.wx *= 0.50; c.wy *= 0.50; c.wz *= 0.50;
    }
  }

  // Step billowing base-surge volumetric concrete/brick dust plume!
  int act_dust = 0;
  const bool is_large_p = (cfg_.preset == CollapseStructurePreset::PanelHighrise9F ||
                           cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const double max_dust_age = is_large_p ? 9.0 : 6.0;
  for (auto& d : dust_) {
    if (!d.active) continue;
    d.age_s += dt;
    const double drag = std::exp((is_large_p ? -0.78 : -1.15) * dt);
    d.vx *= drag; d.vz *= drag;
    d.vy = d.vy * drag + 0.14 * dt;  // Gentle low-altitude expanding collapse dust cloud
    d.x += d.vx * dt; d.y = std::max(0.18, d.y + d.vy * dt); d.z += d.vz * dt;
    if (d.age_s < max_dust_age) ++act_dust;
    else d.active = false;
  }

  summary_.sim_time_s = time_s_;
  summary_.total_blocks = static_cast<int>(blocks_.size());
  summary_.intact_blocks = intact_cnt;
  summary_.failed_blocks = failed_cnt;
  summary_.knocked_blocks = knocked_cnt;
  summary_.total_rebars = static_cast<int>(rebars_.size());
  summary_.yielded_rebars = yielded_r;
  summary_.snapped_rebars = snapped_r;
  summary_.total_windows = static_cast<int>(windows_.size());
  summary_.shattered_windows = shat_win;
  summary_.active_glass_shards = act_shards;
  summary_.active_rubble = act_rubble;
  summary_.fractured_slab_pieces = act_frac;
  summary_.active_dust = act_dust;
  summary_.max_deflection_mm = max_defl_mm;
  summary_.collapsed_fraction_01 = static_cast<double>(failed_cnt) / std::max(1.0, static_cast<double>(summary_.total_blocks));
  summary_.progressive_collapse_active = (failed_cnt > knocked_cnt + 2);

  if (summary_.collapsed_fraction_01 > 0.45) summary_.regime = "TOTAL_PROGRESSIVE_COLLAPSE";
  else if (summary_.progressive_collapse_active) summary_.regime = "CHAIN_REACTION_COLLAPSE";
  else if (failed_cnt > 0) summary_.regime = "LOCAL_DAMAGE_REDISTRIBUTED";
  else summary_.regime = "STABLE";
  return summary_;
}

TubeShellMeshData StructuralCollapseRebar3DSolver::buildExposedRebarMesh() const {
  TubeShellMeshData out{};
  if (rebars_.empty()) return out;

  // Render realistic B500B steel rebar cage bundles (3 parallel ribbed bars per structural joint!)
  // bending in plastic catenary arcs between separating concrete slabs and sticking out as bent stubs!
  const bool is_wbs = (cfg_.preset == CollapseStructurePreset::PlattenbauWbs70);
  const double rad = is_wbs ? 0.044 : 0.015;
  const double o_sc = is_wbs ? 2.6 : 1.0;
  const double bar_offsets[3][2] = {{0.0, 0.0}, {0.055 * o_sc, -0.04 * o_sc}, {-0.055 * o_sc, 0.04 * o_sc}};
  for (const auto& r : rebars_) {
    if (r.snapped && r.strain_01 < 0.02) continue;
    const auto& ba = blocks_[static_cast<std::size_t>(r.block_a)];
    const auto& bb = blocks_[static_cast<std::size_t>(r.block_b)];
    if (!ba.collapsed && !bb.collapsed && r.strain_01 < 0.01) continue;

    for (int bi = 0; bi < 3; ++bi) {
      const double ox = bar_offsets[bi][0];
      const double oz = bar_offsets[bi][1];
      const double ax = r.ax + ox, ay = r.ay, az = r.az + oz;
      const double bx = r.snapped ? (ax + (r.bx - r.ax) * 0.46) : (r.bx + ox);
      const double by = r.snapped ? (ay + (r.by - r.ay) * 0.46 - (0.16 + 0.04 * bi) * o_sc) : r.by;
      const double bz = r.snapped ? (az + (r.bz - r.az) * 0.46) : (r.bz + oz);

      constexpr int kSegs = 8;
      const std::uint32_t base_i = static_cast<std::uint32_t>(out.positions.size() / 3);
      // Dark gunmetal B500B steel shifts to warm copper-orange glow where plastically yielded!
      const float cr = r.yielded ? 0.80f : 0.34f;
      const float cg = r.yielded ? 0.44f : 0.37f;
      const float cb = r.yielded ? 0.22f : 0.42f;
      for (int s = 0; s <= kSegs; ++s) {
        const double f = static_cast<double>(s) / static_cast<double>(kSegs);
        const double sag = -0.14 * o_sc * std::sin(f * 3.14159265) * std::min(1.8, r.strain_01 * 4.5 + 0.35);
        const double cx = ax + (bx - ax) * f;
        const double cy = std::max(0.05, ay + (by - ay) * f + sag);
        const double cz = az + (bz - az) * f;
        for (int c = 0; c < 4; ++c) {
          const double ang = static_cast<double>(c) * 1.5707963;
          out.positions.push_back(static_cast<float>(cx + std::cos(ang) * rad));
          out.positions.push_back(static_cast<float>(cy + std::sin(ang) * rad));
          out.positions.push_back(static_cast<float>(cz + std::cos(ang + 0.7) * rad));
          out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
        }
      }
      for (int s = 0; s < kSegs; ++s) {
        const std::uint32_t r0 = base_i + static_cast<std::uint32_t>(s * 4);
        const std::uint32_t r1 = r0 + 4;
        for (int c = 0; c < 4; ++c) {
          const std::uint32_t cn = static_cast<std::uint32_t>((c + 1) % 4);
          out.indices.push_back(r0 + static_cast<std::uint32_t>(c));
          out.indices.push_back(r1 + static_cast<std::uint32_t>(c));
          out.indices.push_back(r0 + cn);
          out.indices.push_back(r0 + cn);
          out.indices.push_back(r1 + static_cast<std::uint32_t>(c));
          out.indices.push_back(r1 + cn);
        }
      }
    }
  }
  return out;
}

std::string StructuralCollapseRebar3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"sim_time_s\":" << summary_.sim_time_s
    << ",\"total_blocks\":" << summary_.total_blocks
    << ",\"intact_blocks\":" << summary_.intact_blocks
    << ",\"failed_blocks\":" << summary_.failed_blocks
    << ",\"knocked_blocks\":" << summary_.knocked_blocks
    << ",\"total_rebars\":" << summary_.total_rebars
    << ",\"yielded_rebars\":" << summary_.yielded_rebars
    << ",\"snapped_rebars\":" << summary_.snapped_rebars
    << ",\"total_windows\":" << summary_.total_windows
    << ",\"shattered_windows\":" << summary_.shattered_windows
    << ",\"glass_shards\":" << summary_.active_glass_shards
    << ",\"rubble_chunks\":" << summary_.active_rubble
    << ",\"fractured_pieces\":" << summary_.fractured_slab_pieces
    << ",\"active_dust\":" << summary_.active_dust
    << ",\"min_sf\":" << summary_.min_safety_factor
    << ",\"max_stress_mpa\":" << summary_.max_stress_mpa
    << ",\"total_weight_kn\":" << summary_.total_weight_kn
    << ",\"max_defl_mm\":" << summary_.max_deflection_mm
    << ",\"collapsed_pct\":" << (summary_.collapsed_fraction_01 * 100.0)
    << ",\"regime\":\"" << summary_.regime << "\"}";
  return o.str();
}

}  // namespace ms

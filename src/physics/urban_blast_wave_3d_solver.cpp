// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/urban_blast_wave_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kP0Kpa = 101.325;
constexpr double kC0 = 340.3;

double clampV(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

double hashDet(int s) noexcept {
  unsigned int x = static_cast<unsigned int>(s * 747796405u + 2891336453u);
  x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
  x = (x >> 22u) ^ x;
  return static_cast<double>(x & 0xFFFFu) / 32768.0 - 1.0;
}

}  // namespace

UrbanBlastPreset parseUrbanBlastPreset(const std::string& s) noexcept {
  if (s == "extreme_50kt_east" || s == "50kt") return UrbanBlastPreset::ExtremeMach50KtEast;
  if (s == "port_plant_20t_east" || s == "20t" || s == "port") return UrbanBlastPreset::PortPlantExplosion20tEast;
  return UrbanBlastPreset::MegaAirburst15KtEast;
}

const char* urbanBlastPresetLabel(UrbanBlastPreset p) noexcept {
  switch (p) {
    case UrbanBlastPreset::MegaAirburst15KtEast: return "airburst_15kt_east";
    case UrbanBlastPreset::ExtremeMach50KtEast: return "extreme_50kt_east";
    case UrbanBlastPreset::PortPlantExplosion20tEast: return "port_plant_20t_east";
  }
  return "airburst_15kt_east";
}

UrbanBlastWave3DSolver::UrbanBlastWave3DSolver(const UrbanBlastWaveConfig& cfg) {
  configure(cfg);
}

void UrbanBlastWave3DSolver::configure(const UrbanBlastWaveConfig& cfg) {
  cfg_ = cfg;
  if (cfg_.yield_tons_tnt <= 0.0) {
    switch (cfg_.preset) {
      case UrbanBlastPreset::MegaAirburst15KtEast:
        cfg_.yield_tons_tnt = 15000.0;
        cfg_.east_standoff_m = 1100.0;
        cfg_.hob_m = 320.0;
        break;
      case UrbanBlastPreset::ExtremeMach50KtEast:
        cfg_.yield_tons_tnt = 50000.0;
        cfg_.east_standoff_m = 1100.0;
        cfg_.hob_m = 350.0;
        break;
      case UrbanBlastPreset::PortPlantExplosion20tEast:
        cfg_.yield_tons_tnt = 20.0;
        cfg_.east_standoff_m = 130.0;
        cfg_.hob_m = 4.0;
        break;
    }
  }
  cfg_.yield_tons_tnt = clampV(cfg_.yield_tons_tnt, 5.0, 100000.0);
  cfg_.east_standoff_m = clampV(cfg_.east_standoff_m, 75.0, 2600.0);
  cfg_.hob_m = clampV(cfg_.hob_m, 0.0, 650.0);
  cfg_.structural_strength = clampV(cfg_.structural_strength, 0.45, 1.85);
  buildDistrict();
  detonateFromEast();
}

void UrbanBlastWave3DSolver::setLiveParams(double yield_tons_tnt, double east_standoff_m, double structural_strength) {
  cfg_.yield_tons_tnt = clampV(yield_tons_tnt, 5.0, 100000.0);
  cfg_.east_standoff_m = clampV(east_standoff_m, 75.0, 2600.0);
  cfg_.structural_strength = clampV(structural_strength, 0.45, 1.85);
}

void UrbanBlastWave3DSolver::armIntactDistrict() {
  buildDistrict();
  detonated_ = false;
  blast_age_s_ = 0.0;
  wavefront_x_m_ = start_x_m_;
  summary_ = {};
  summary_.wavefront_x_m = start_x_m_;
  summary_.panels_total = static_cast<int>(panels_.size());
  summary_.masonry_total = static_cast<int>(masonry_.size());
  summary_.windows_total = static_cast<int>(windows_.size());
  summary_.trees_total = static_cast<int>(trees_.size());
  int ch_tot = 0;
  for (const auto& m : masonry_) if (m.kind == 0) ++ch_tot;
  summary_.chimney_bricks_total = ch_tot;
  summary_.status_label = "DISTRICT ARMED — LAUNCH EAST BLAST WAVE";
}

void UrbanBlastWave3DSolver::detonateFromEast() {
  buildDistrict();
  detonated_ = true;
  blast_age_s_ = 0.0;
  wavefront_x_m_ = start_x_m_;
  const double p_east = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, std::max(30.0, cfg_.east_standoff_m - 45.0), cfg_.hob_m);
  const double mach_e = std::sqrt(1.0 + 0.8571428 * (p_east / kP0Kpa));
  visual_wave_speed_ms_ = clampV(42.0 + 24.0 * (mach_e - 1.0), 48.0, 82.0);
  summary_.blast_phase = 1;
  summary_.status_label = "EAST THERMAL FLASH -> SUPERSONIC MACH FRONT APPROACHING";
}

void UrbanBlastWave3DSolver::buildDistrict() {
  panels_.clear();
  masonry_.clear();
  windows_.clear();
  silos_.clear();
  poles_.clear();
  trees_.clear();
  branches_.clear();
  particles_.clear();
  sim_time_s_ = 0.0;
  blast_age_s_ = 0.0;
  hall_frame_sway_rad_ = 0.0;
  hall_frame_sway_vel_ = 0.0;
  peak_wind_west_seen_ = 0.0;
  peak_suction_east_seen_ = 0.0;
  chimney_cracked_ = false;
  dust_tick_ = 0;

  int pid = 0;
  auto addPanel = [&](int grp, double x, double y, double z, double hx, double hy, double hz,
                      double rx, double ry, double rz, double fail_p, double refl) {
    UrbanCladdingPanel3D p{};
    p.id = pid++;
    p.group = grp;
    p.x = x; p.y = y; p.z = z;
    p.hx = hx; p.hy = hy; p.hz = hz;
    p.rx = rx; p.ry = ry; p.rz = rz;
    p.fail_p_kpa = fail_p * cfg_.structural_strength;
    p.reflected_mul = refl;
    panels_.push_back(p);
  };

  int mid = 0;
  auto addBlock = [&](int kind, int sec, int fl, int var,
                      double x, double y, double z, double hx, double hy, double hz,
                      double rx, double ry, double rz, double fail_p, double refl) {
    UrbanMasonryBlock3D b{};
    b.id = mid++;
    b.kind = kind;
    b.section = sec;
    b.floor = fl;
    b.variant = var;
    b.x = x; b.y = y; b.z = z;
    b.hx = hx; b.hy = hy; b.hz = hz;
    b.rx = rx; b.ry = ry; b.rz = rz;
    b.fail_p_kpa = fail_p * cfg_.structural_strength;
    b.reflected_mul = refl;
    masonry_.push_back(b);
  };

  // ============================================================================================
  // 1. STEEL PORTAL-FRAME INDUSTRIAL HALL #1 (EAST: x in [+16, +40], z in [-21, -7], H = 9.2 m)
  //    Brick plinth along East wall + 34 crumpling corrugated metal wall/roof panels!
  // ============================================================================================
  // Lower brick plinth blocks on East windward wall (6 blocks)
  for (int c = 0; c < 6; ++c) {
    const double cz = -19.8 + c * 2.32;
    addBlock(6, c, 0, 0, 40.05, 0.75, cz, 0.22, 0.75, 1.12, 0.0, 0.0, 0.0, 38.0 + 4.0 * std::abs(c - 2.5), 2.15);
  }
  // East windward gable corrugated metal sheets above plinth (6 sheets)
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      addPanel(0, 40.08, 3.35 + row * 3.75, -18.6 + col * 4.6, 0.06, 1.82, 2.25,
               0.0, 0.0, 0.0, 11.0 + 1.8 * row, 2.25);
    }
  }
  // South & North corrugated side sheets (12 sheets)
  for (int bx = 0; bx < 6; ++bx) {
    const double cx = 18.0 + bx * 4.0;
    addPanel(0, cx, 4.6, -6.95, 1.96, 4.45, 0.06, 0.0, 0.0, 0.0, 15.0 + 1.0 * (5 - bx), 1.15);
    addPanel(0, cx, 4.6, -21.05, 1.96, 4.45, 0.06, 0.0, 0.0, 0.0, 15.5 + 1.0 * (5 - bx), 1.15);
  }
  // West leeward gable sheets (4 sheets)
  for (int col = 0; col < 2; ++col) {
    for (int row = 0; row < 2; ++row) {
      addPanel(0, 15.95, 2.35 + row * 4.45, -17.4 + col * 6.8, 0.06, 2.18, 3.30,
               0.0, 0.0, 0.0, 17.5, 0.90);
    }
  }
  // Pitched corrugated steel roof sheets (12 sheets)
  for (int bx = 0; bx < 6; ++bx) {
    const double cx = 18.0 + bx * 4.0;
    addPanel(1, cx, 9.85, -10.5, 1.96, 0.06, 3.65,  0.22, 0.0, 0.0, 12.2 + 1.2 * (5 - bx), 1.32);
    addPanel(1, cx, 9.85, -17.5, 1.96, 0.06, 3.65, -0.22, 0.0, 0.0, 12.6 + 1.2 * (5 - bx), 1.32);
  }
  int wid = 0;
  for (int bx = 0; bx < 6; ++bx) {
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 1;
    w.section = bx;
    w.floor = 1;
    w.x = 18.0 + bx * 4.0;
    w.y = 7.45;
    w.z = -6.88;
    w.w = 2.6;
    w.h = 1.30;
    w.fail_p_kpa = 7.5 * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // Heavy Steel Rail Tank Car parked on the industrial rail spur beside Hall #1!
  tank_car_ = {};
  tank_car_.x = 31.0;
  tank_car_.y = 1.85;
  tank_car_.z = -22.7;

  // ============================================================================================
  // 2. 26 m HOLLOW BRICK INDUSTRIAL SMOKESTACK (x=+22, z=+12.5):
  //    12 TIERS x 6 CURVED BRICK-MASONRY ARC SEGMENTS = 72 INDIVIDUAL 6-DOF SEGMENTS!
  //    Hollow core exposes dark soot flue inside when upper tiers crack & shatter into bricks!
  // ============================================================================================
  constexpr int kChimTiers = 12;
  constexpr int kChimArcs = 6;
  const double tier_h = 26.0 / static_cast<double>(kChimTiers);
  for (int ti = 0; ti < kChimTiers; ++ti) {
    const double r_mid = 1.56 - 0.056 * ti;
    const double wall_t = 0.28 - 0.008 * ti;
    const double chord = (2.0 * kPi * r_mid) / static_cast<double>(kChimArcs) * 0.98;
    const double y_c = (ti + 0.5) * tier_h;
    const double phase = (ti % 2 == 1) ? (kPi / static_cast<double>(kChimArcs)) : 0.0;  // Staggered masonry bond!
    const int col_var = (ti >= 8) ? ((ti % 2 == 0) ? 1 : 2) : 0;  // Top 4 tiers: red/white aviation stripes!
    for (int ai = 0; ai < kChimArcs; ++ai) {
      const double ang = phase + (2.0 * kPi * ai) / static_cast<double>(kChimArcs);
      const double ax = 22.0 + std::cos(ang) * r_mid;
      const double az = 12.5 + std::sin(ang) * r_mid;
      // Lower 3 tiers strongly reinforced; windward East arcs (cos(ang)>0) crack FIRST at tier 3..4!
      const double east_bias = (std::cos(ang) > 0.1) ? -3.2 : 1.5;
      const double fail_p = (ti < 3) ? (105.0 - 10.0 * ti) : (23.0 + 1.4 * (ti - 3) + east_bias + 1.8 * hashDet(ti * 17 + ai));
      addBlock(0, ti, ai, col_var, ax, y_c, az, wall_t * 0.52, tier_h * 0.495, chord * 0.51,
               0.0, -ang, 0.0, fail_p, 1.55);
    }
  }

  // 2 Tall Steel Chemical Silos (East yard x=+34)
  silos_.push_back({34.0, 12.0, 3.1, 13.0, 0.0, 0.0, 0.0});
  silos_.push_back({34.5, 20.5, 2.8, 11.5, 0.0, 0.0, 0.0});

  // ============================================================================================
  // 3. BRICK INDUSTRIAL WORKSHOP #2 (x in [+10, +26], z in [+18, +28], H = 6.5 m):
  //    TRUE STAGGERED BRICK-BY-BRICK WALLS (108 INDIVIDUAL 6-DOF MASONRY BLOCKS!) + 8 ROOF SHEETS!
  //    Center-span breaks out first (plate yield-line envelope) leaving jagged brick corner teeth!
  // ============================================================================================
  const int rows_b = 5;
  const double bh = 1.26;
  // East windward brick wall (x = 26.0, z in [18.2..27.8]): 5 rows x 6 staggered brick blocks = 30 blocks!
  for (int r = 0; r < rows_b; ++r) {
    const int cols = 6;
    const double bw = 9.6 / cols;
    const double stag = (r % 2 == 1) ? (bw * 0.25) : -bw * 0.25;
    for (int c = 0; c < cols; ++c) {
      const double cz = 18.2 + (c + 0.5) * bw + stag * (c > 0 && c < cols - 1 ? 1.0 : 0.0);
      const double cy = (r + 0.5) * bh;
      // Plate bending envelope: center & upper rows shatter FIRST, bottom corners hold longer as jagged teeth!
      const double edge_dist = std::min(static_cast<double>(c), static_cast<double>(cols - 1 - c));
      const double corner_boost = (r == 0 ? 34.0 : 0.0) + (edge_dist < 0.5 ? 22.0 : (edge_dist < 1.5 ? 8.0 : 0.0));
      const double fail_p = 20.0 + corner_boost - 2.2 * r + 3.0 * hashDet(r * 31 + c * 7);
      addBlock(1, c, r, (r + c) % 3, 26.0, cy, cz, 0.24, bh * 0.49, bw * 0.49,
               0.0, 0.0, 0.0, fail_p, 2.20);
    }
  }
  // North boulevard-facing brick wall (z = 18.0, x in [10.2..25.8], with 4 real window openings!): 38 blocks!
  for (int r = 0; r < rows_b; ++r) {
    const int cols = 9;
    const double bw = 15.6 / cols;
    for (int c = 0; c < cols; ++c) {
      // Leave real hollow window openings on rows 1 & 2 at odd columns (1, 3, 5, 7)!
      if ((r == 1 || r == 2) && (c % 2 == 1)) continue;
      const double cx = 10.2 + (c + 0.5) * bw;
      const double cy = (r + 0.5) * bh;
      const double base_hold = (r == 0 ? 36.0 : (r == 1 ? 18.0 : 4.0));
      const double east_vuln = (c >= 6 ? -5.0 : (c <= 1 ? 14.0 : 0.0));
      addBlock(1, c, r, (r + c) % 3, cx, cy, 18.0, bw * 0.49, bh * 0.49, 0.24,
               0.0, 0.0, 0.0, 26.0 + base_hold + east_vuln + 3.5 * hashDet(r * 41 + c * 11), 1.35);
    }
  }
  // South brick wall (z = 28.0): 25 blocks (5 rows x 5 cols)
  for (int r = 0; r < rows_b; ++r) {
    const int cols = 5;
    const double bw = 15.6 / cols;
    for (int c = 0; c < cols; ++c) {
      const double cx = 10.2 + (c + 0.5) * bw;
      const double cy = (r + 0.5) * bh;
      const double base_hold = (r == 0 ? 40.0 : (r == 1 ? 22.0 : 6.0));
      addBlock(1, c, r, (r + c) % 3, cx, cy, 28.0, bw * 0.49, bh * 0.49, 0.24,
               0.0, 0.0, 0.0, 28.0 + base_hold + 3.0 * hashDet(r * 47 + c * 13), 1.25);
    }
  }
  // West leeward brick wall (x = 10.0): 15 blocks (5 rows x 3 cols — upper center blows out Westward!)
  for (int r = 0; r < rows_b; ++r) {
    const int cols = 3;
    const double bw = 9.6 / cols;
    for (int c = 0; c < cols; ++c) {
      const double cz = 18.2 + (c + 0.5) * bw;
      const double cy = (r + 0.5) * bh;
      const double base_hold = (r < 2 ? 38.0 : 8.0);
      addBlock(1, c, r, (r + c) % 3, 10.0, cy, cz, 0.24, bh * 0.49, bw * 0.49,
               0.0, 0.0, 0.0, 30.0 + base_hold + 3.0 * hashDet(r * 53 + c * 17), 1.05);
    }
  }
  // Brick Workshop #2 corrugated roof sheets (8 sheets) & 4 glass factory windows inside the brick openings!
  for (int bx = 0; bx < 4; ++bx) {
    const double cx = 12.0 + bx * 4.0;
    addPanel(2, cx, 6.75, 20.5, 1.98, 0.07, 2.65, -0.18, 0.0, 0.0, 15.0, 1.25);
    addPanel(2, cx, 6.75, 25.5, 1.98, 0.07, 2.65,  0.18, 0.0, 0.0, 15.5, 1.25);
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 2;
    w.section = bx;
    w.floor = 0;
    w.x = 10.2 + (1 + 2 * bx + 0.5) * (15.6 / 9.0);
    w.y = 2.0 * bh;
    w.z = 17.92;
    w.w = 1.72;
    w.h = 2.48;
    w.fail_p_kpa = 8.5 * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // ============================================================================================
  // 4. 2-STORY TIMBER SUBURBAN HOUSE (CENTER: x in [-9, +3], z in [+12, +21]):
  //    12-BRICK MASONRY STOVE CHIMNEY + 16 ROOF TILES + 12 WALL PLANKS + 10 ROOF RAFTERS!
  // ============================================================================================
  // Masonry stove chimney rising through roof center (12 individual brick blocks!)
  for (int ci = 0; ci < 12; ++ci) {
    const double cy = 0.45 + (ci / 2) * 1.45;
    const double cx = -2.6 + (ci % 2 == 0 ? -0.35 : 0.35);
    addBlock(5, ci % 2, ci / 2, 0, cx, cy, 16.5, 0.34, 0.70, 0.52,
             0.0, 0.0, 0.0, (ci < 6 ? 68.0 : 34.0 + 3.0 * hashDet(ci * 19)), 1.45);
  }
  // 16 Individual Terracotta Roof Tile Slabs (4 cols x 2 rows x 2 slopes!)
  for (int sl = 0; sl < 2; ++sl) {
    const double sgn = (sl == 0) ? -1.0 : 1.0;
    for (int col = 0; col < 4; ++col) {
      for (int row = 0; row < 2; ++row) {
        const double cx = -7.5 + col * 3.0;
        const double cz = 16.5 + sgn * (1.25 + row * 2.15);
        const double cy = 7.75 - row * 0.92;
        addPanel(4, cx, cy, cz, 1.46, 0.07, 1.18, sgn * 0.42, 0.0, 0.0,
                 14.0 + 1.5 * (3 - col) + 1.2 * row, 1.38);
      }
    }
  }
  // 10 Exposed Timber Roof Rafter Beams (fly off after roof tiles strip!)
  for (int rf = 0; rf < 5; ++rf) {
    const double rx = -8.4 + rf * 2.85;
    addPanel(6, rx, 7.15, 14.3, 0.10, 0.14, 2.55, -0.42, 0.0, 0.0, 22.0 + 1.5 * (4 - rf), 1.25);
    addPanel(6, rx, 7.15, 18.7, 0.10, 0.14, 2.55,  0.42, 0.0, 0.0, 22.5 + 1.5 * (4 - rf), 1.25);
  }
  // 16 Individual Painted Timber Wall Siding Planks (East, North, South, West!)
  for (int row = 0; row < 4; ++row) {
    const double py = 0.8 + row * 1.52;
    addPanel(3,  3.0, py, 16.5, 0.10, 0.74, 4.45, 0.0, 0.0, 0.0, 16.5 + 1.2 * (3 - row), 2.25);  // East wall
    addPanel(3, -9.0, py, 16.5, 0.10, 0.74, 4.45, 0.0, 0.0, 0.0, 22.5 + 1.0 * (3 - row), 1.00);  // West wall
  }
  for (int col = 0; col < 2; ++col) {
    for (int row = 0; row < 2; ++row) {
      const double px = -6.0 + col * 6.0;
      const double py = 1.6 + row * 3.1;
      addPanel(3, px, py, 12.0, 2.95, 1.52, 0.10, 0.0, 0.0, 0.0, 19.5 + 1.8 * (1 - col), 1.25);
      addPanel(3, px, py, 21.0, 2.95, 1.52, 0.10, 0.0, 0.0, 0.0, 20.0 + 1.8 * (1 - col), 1.25);
    }
  }

  // ============================================================================================
  // 5. 5-STORY RESIDENTIAL APARTMENT BLOCK (WEST-NORTH: x in [-32, -4], z in [-21, -9], H = 16.0 m):
  //    NO MONOLITHIC ROOM CUBES!! Built from:
  //      - Persistent interior RC columns & room partition cross-walls (rendered in scene bridge!)
  //      - 20 individual precast exterior South facade wall panels (pier + spandrel strips around windows!)
  //      - 10 individual East gable exterior precast wall panels (2 cols x 5 floors — blow inward/out exposing rooms!)
  //      - 16 individual cantilevered concrete balcony slabs + rails (snap & drop independently!)
  //      - 20 individual reinforced concrete floor slabs (collapse ONLY on 50 kt extreme East bays!)
  //      - 45 individual breakable architectural windows!
  // ============================================================================================
  for (int sec = 0; sec < 4; ++sec) {
    const double sx = -28.5 + sec * 7.0;  // sec 0=-28.5 (West) .. sec 3=-7.5 (East!)
    // Roof parapet slabs (2 per section = 8 slabs)
    addPanel(5, sx - 1.7, 16.25, -9.15, 1.70, 0.42, 0.22, 0.0, 0.0, 0.0, 22.0 + (3 - sec) * 3.0, 1.35);
    addPanel(5, sx + 1.7, 16.25, -9.15, 1.70, 0.42, 0.22, 0.0, 0.0, 0.0, 21.0 + (3 - sec) * 3.0, 1.35);

    for (int fl = 0; fl < 5; ++fl) {
      const double fy_floor = fl * 3.16;
      const double fy_mid = fy_floor + 1.58;
      // Individual RC Floor/Ceiling Slab per section per floor (kind 3 — holds at 15 kt, fails on East bays at 50 kt!)
      const double slab_fail = (sec == 3 ? 84.0 : (sec == 2 ? 106.0 : 148.0)) + (4 - fl) * 5.0;
      addBlock(3, sec, fl, 0, sx, fy_floor + 3.04, -15.0, 3.45, 0.16, 5.95,
               0.0, 0.0, 0.0, slab_fail, sec == 3 ? 1.75 : 1.25);

      // Individual South Boulevard Exterior Precast Wall Panel (spandrel/pier — blows off to expose real rooms!)
      // East section panels blow off even at 15 kt; mid-West panels blow off at 50 kt!
      const double ext_fail = (sec == 3 ? 42.0 : (sec == 2 ? 56.0 : (sec == 1 ? 82.0 : 112.0)))
                              + (4 - fl) * 3.2 + 4.0 * hashDet(sec * 29 + fl * 7);
      addBlock(2, sec, fl, 0, sx, fy_floor + 0.62, -9.05, 3.44, 0.62, 0.22,
               0.0, 0.0, 0.0, ext_fail, 1.35);
      // Central pier between the 2 windows of each bay
      addBlock(2, sec, fl, 1, sx, fy_mid + 0.25, -9.05, 0.74, 0.96, 0.22,
               0.0, 0.0, 0.0, ext_fail + 4.0, 1.35);

      // Cantilevered Concrete Balcony Slab (floors 1..4 — kind 4, snaps off under blast suction/overpressure!)
      if (fl >= 1) {
        const double balc_fail = (sec == 3 ? 34.0 : (sec == 2 ? 46.0 : 72.0)) + 4.0 * hashDet(sec * 19 + fl * 11);
        addBlock(4, sec, fl, 0, sx, fy_floor + 0.18, -8.35, 1.45, 0.14, 0.68,
                 0.0, 0.0, 0.0, balc_fail, 1.45);
      }

      // 2 Boulevard-facing South windows per section per floor = 40 windows!
      for (int wi = 0; wi < 2; ++wi) {
        UrbanWindowPane3D w{};
        w.id = wid++;
        w.building = 0;
        w.section = sec;
        w.floor = fl;
        w.x = sx - 1.70 + wi * 3.40;
        w.y = fy_floor + 2.02;
        w.z = -9.02;
        w.w = 1.65;
        w.h = 1.55;
        w.fail_p_kpa = (6.6 + 0.7 * ((sec + fl + wi) % 4)) * cfg_.structural_strength;
        windows_.push_back(w);
      }
    }
  }
  // 10 Individual East Gable Precast Wall Panels (x = -4.02, 2 cols x 5 floors — face DIRECT reflected East blast!)
  for (int fl = 0; fl < 5; ++fl) {
    const double fy_mid = fl * 3.16 + 1.58;
    for (int col = 0; col < 2; ++col) {
      const double ez = -18.0 + col * 6.0;
      const double gable_fail = 44.0 + (4 - fl) * 4.5 + 5.0 * hashDet(fl * 23 + col * 13);
      addBlock(2, 3, fl, 2, -4.02, fy_mid, ez, 0.24, 1.52, 2.92,
               0.0, 0.0, 0.0, gable_fail, 2.20);
    }
    // 5 East-gable windows
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 0;
    w.section = 3;
    w.floor = fl;
    w.x = -3.96;
    w.y = fl * 3.16 + 1.75;
    w.z = -15.0;
    w.w = 1.85;
    w.h = 1.55;
    w.yaw_rad = 0.5 * kPi;
    w.normal_x = 1.0;
    w.fail_p_kpa = (5.4 + 0.5 * fl) * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // ============================================================================================
  // 6. OPEN 4-LEG HV LATTICE POWER PYLON & 8 STREETLAMPS + 16 GENUINE DRIVESIM HIGH+ GLB TREES
  // ============================================================================================
  poles_.push_back({0, 46.5, 14.0, 21.0, 0.0, 0.0, false});
  const double lamp_xs[8] = {42.0, 28.0, 14.0, 0.0, -14.0, -28.0, -40.0, -50.0};
  for (int i = 0; i < 8; ++i) {
    poles_.push_back({1, lamp_xs[i], (i % 2 == 0) ? -4.8 : 4.8, 7.2, 0.0, 0.0, false});
  }

  struct TSpot { double x, z, h, d, cr; TreeSpeciesKind sp; };
  const TSpot tspots[16] = {
      { 46.0,  -7.2, 10.6, 0.48, 3.3, TreeSpeciesKind::Broadleaf},
      { 45.0,   7.5, 12.8, 0.44, 2.9, TreeSpeciesKind::Conifer},
      { 31.5,   6.6, 10.2, 0.47, 3.2, TreeSpeciesKind::Broadleaf},
      { 15.5,   7.0, 12.4, 0.43, 2.8, TreeSpeciesKind::Conifer},
      {  8.5,  -7.2, 10.8, 0.50, 3.4, TreeSpeciesKind::Broadleaf},
      {  4.5,   7.4,  9.8, 0.46, 3.1, TreeSpeciesKind::Broadleaf},
      { -5.0,  -6.4, 10.4, 0.48, 3.2, TreeSpeciesKind::Broadleaf},
      {-14.0,   7.2, 12.6, 0.44, 2.9, TreeSpeciesKind::Conifer},
      {-21.0,  -6.4, 10.5, 0.49, 3.3, TreeSpeciesKind::Broadleaf},
      {-26.0,   7.5, 10.2, 0.47, 3.2, TreeSpeciesKind::Broadleaf},
      {-36.0,  -7.5, 13.0, 0.45, 2.9, TreeSpeciesKind::Conifer},
      {-38.0,   8.0, 10.8, 0.50, 3.4, TreeSpeciesKind::Broadleaf},
      {-46.0, -14.0, 11.4, 0.52, 3.5, TreeSpeciesKind::Broadleaf},
      {-46.0,  15.0, 13.2, 0.46, 3.0, TreeSpeciesKind::Conifer},
      { 21.0,  -5.6,  2.5, 0.11, 1.5, TreeSpeciesKind::Shrub},
      {-12.0,  -5.6,  2.6, 0.11, 1.5, TreeSpeciesKind::Shrub},
  };
  for (int i = 0; i < 16; ++i) {
    BlastTreeInstance3D tr{};
    tr.id = i;
    tr.species = tspots[i].sp;
    tr.x = tspots[i].x;
    tr.z = tspots[i].z;
    tr.height_m = tspots[i].h;
    tr.trunk_diam_m = tspots[i].d;
    tr.crown_radius_m = tspots[i].cr;
    tr.yaw_rad = static_cast<double>(i) * 1.618;
    tr.blast_dir_x = -1.0;
    tr.blast_dir_z = 0.0;
    tr.snap_height_norm = 0.27 + 0.10 * std::abs(hashDet(i * 19 + 5));
    trees_.push_back(tr);
  }
}

void UrbanBlastWave3DSolver::sampleWaveAtX(double x_m, double t_blast_s,
                                           double& out_p_kpa, double& out_q_kpa,
                                           double& out_wind_x_ms) const noexcept {
  out_p_kpa = 0.0;
  out_q_kpa = 0.0;
  out_wind_x_ms = 0.0;
  if (!detonated_ || t_blast_s <= 0.0) return;

  const double t_arr = std::max(0.0, (start_x_m_ - x_m) / std::max(25.0, visual_wave_speed_ms_));
  if (t_blast_s < t_arr) return;

  const double r_phys = std::max(24.0, cfg_.east_standoff_m - x_m);
  const double p_so = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, r_phys, cfg_.hob_m);
  const double q_so = TreeBlastWave3DSolver::analyticalRankineDynamicPressureKpa(p_so);
  const double u_peak = (5.0 * p_so / (7.0 * kP0Kpa)) * kC0 /
                        std::sqrt(1.0 + (6.0 * p_so) / (7.0 * kP0Kpa));

  const double w_cube = std::cbrt(std::max(1.0, cfg_.yield_tons_tnt));
  const double t_pos = clampV(0.55 + 0.028 * w_cube, 0.65, 1.55);
  const double tau = (t_blast_s - t_arr) / t_pos;
  const double b = clampV(0.85 + 0.35 * (p_so / kP0Kpa), 0.85, 2.2);

  if (tau <= 1.0) {
    const double f_p = (1.0 - tau) * std::exp(-b * tau);
    const double f_u = (1.0 - tau) * std::exp(-0.55 * b * tau);
    out_p_kpa = p_so * f_p;
    out_q_kpa = q_so * f_u * f_u;
    out_wind_x_ms = -u_peak * f_u;
  } else if (tau <= 2.65) {
    const double s = (tau - 1.0) / 1.65;
    const double neg = std::sin(kPi * s) * std::exp(-1.15 * s);
    out_p_kpa = -std::min(22.0, 0.24 * p_so) * neg;
    out_q_kpa = -0.14 * q_so * neg;
    out_wind_x_ms = +0.34 * u_peak * neg;
  }
}

void UrbanBlastWave3DSolver::spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                                           double scale, double life_s, double scorch, int kind,
                                           int count, int seed_base, int dust_mat) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 1280) particles_.erase(particles_.begin());
    const int sd = seed_base * 97 + k * 37 + static_cast<int>(sim_time_s_ * 120.0);
    UrbanDebrisParticle3D p{};
    p.x = x + 0.60 * hashDet(sd + 1);
    p.y = std::max(0.22, y + 0.50 * hashDet(sd + 3));
    p.z = z + 0.60 * hashDet(sd + 5);
    p.vx = vx + 5.2 * hashDet(sd + 7);
    p.vy = vy + 3.4 * std::abs(hashDet(sd + 11));
    p.vz = vz + 5.2 * hashDet(sd + 13);
    p.rx = hashDet(sd + 17) * kPi;
    p.ry = hashDet(sd + 19) * kPi;
    p.rz = hashDet(sd + 23) * kPi;
    p.wx = 9.0 * hashDet(sd + 29);
    p.wy = 10.5 * hashDet(sd + 31);
    p.wz = 8.5 * hashDet(sd + 37);
    p.scale = scale * (0.72 + 0.56 * std::abs(hashDet(sd + 41)));
    p.max_age_s = life_s * (0.80 + 0.40 * std::abs(hashDet(sd + 43)));
    p.scorch = scorch;
    p.dust_mat = dust_mat;
    p.kind = kind;
    particles_.push_back(p);
  }
}

void UrbanBlastWave3DSolver::spawnTreeBranch(const BlastTreeInstance3D& tr, double wind_x_ms, int count) {
  for (int k = 0; k < count; ++k) {
    if (branches_.size() >= 40) branches_.erase(branches_.begin());
    const int sd = tr.id * 163 + k * 47 + static_cast<int>(sim_time_s_ * 120.0) + tr.branches_lost * 13;
    BlastBranchChunk3D br{};
    const double frac_h = 0.42 + 0.44 * std::abs(hashDet(sd + 1));
    br.x = tr.x - 0.8 + 0.6 * hashDet(sd + 3);
    br.y = std::max(1.2, tr.height_m * frac_h);
    br.z = tr.z + hashDet(sd + 5) * tr.crown_radius_m * 0.65;
    const double v_west = clampV(wind_x_ms * 0.16 - 4.0, -24.0, 16.0);
    br.vx = v_west;
    br.vy = 2.6 + 4.0 * std::abs(hashDet(sd + 11));
    br.vz = 4.2 * hashDet(sd + 13);
    br.rx = hashDet(sd + 17) * kPi;
    br.ry = hashDet(sd + 19) * kPi;
    br.rz = hashDet(sd + 23) * kPi;
    br.wx = 5.2 * hashDet(sd + 29);
    br.wy = 6.0 * hashDet(sd + 31);
    br.wz = 4.8 * hashDet(sd + 37);
    br.length_m = 1.6 + 1.5 * std::abs(hashDet(sd + 41));
    br.radius_m = 0.06 + 0.05 * std::abs(hashDet(sd + 43));
    br.leaf_frac = clampV(tr.leaf_keep * 0.85, 0.15, 1.0);
    br.scorch = tr.scorch;
    br.species = tr.species;
    branches_.push_back(br);

    spawnParticle(br.x, br.y, br.z, v_west * 1.15, 2.5, 0.0, 0.36, 4.2, tr.scorch, 0, 5, sd + 101);
    spawnParticle(br.x, br.y, br.z, v_west * 1.05, 3.0, 0.0, 0.58, 4.5, tr.scorch, 1, 3, sd + 202);
    spawnParticle(br.x, br.y, br.z, v_west * 1.10, 2.4, 0.0, 0.62, 4.8, tr.scorch, 4, 2, sd + 303);
  }
}

UrbanBlastWaveSummary UrbanBlastWave3DSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 1.0e-4, 0.05);
  sim_time_s_ += dt;
  if (detonated_) {
    blast_age_s_ += dt;
    wavefront_x_m_ = start_x_m_ - visual_wave_speed_ms_ * blast_age_s_;
  }

  const double thermal_flash = detonated_ ? std::exp(-std::pow((blast_age_s_ - 0.12) / 0.32, 2.0)) : 0.0;

  // Precursor ground dust wall kicked up right along the Mach shock front!
  if (detonated_ && wavefront_x_m_ > -64.0 && wavefront_x_m_ < 64.0) {
    ++dust_tick_;
    if (dust_tick_ % 2 == 0) {
      const double z_d = hashDet(dust_tick_ * 43 + 7) * 26.0;
      spawnParticle(wavefront_x_m_ + 1.0, 0.7, z_d, -16.0, 2.4, 0.0, 2.8, 2.5, 0.15, 2, 2, dust_tick_, 0);
    }
  }

  // 1. Step Detachable Cladding / Roof Tiles / Timber Planks / Rafters / Parapets
  int stripped_cnt = 0;
  int timber_lost = 0;
  for (auto& pan : panels_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(pan.x, blast_age_s_, p_kpa, q_kpa, wx);
    if (wx < 0.0) peak_wind_west_seen_ = std::max(peak_wind_west_seen_, -wx);
    if (wx > 0.0) peak_suction_east_seen_ = std::max(peak_suction_east_seen_, wx);

    if (thermal_flash > 0.25 && (pan.group == 3 || pan.group == 4)) {
      pan.scorch = std::min(0.65, pan.scorch + thermal_flash * 0.45 * dt);
    }

    if (!pan.detached) {
      const double p_eff = std::max(0.0, p_kpa) * pan.reflected_mul + 0.55 * std::max(0.0, q_kpa);
      if (p_eff >= pan.fail_p_kpa) {
        pan.detached = true;
        pan.crumple = clampV((p_eff - pan.fail_p_kpa) / 45.0, 0.18, 0.85);
        const double v_west = clampV(wx * 0.26 - 6.5, -36.0, -6.0);
        const bool is_roof = (pan.group == 1 || pan.group == 2 || pan.group == 4 || pan.group == 5 || pan.group == 6);
        pan.vx = v_west;
        pan.vy = is_roof ? (2.4 + 2.4 * std::abs(hashDet(pan.id * 17 + 1)))
                         : (0.7 + 1.6 * std::abs(hashDet(pan.id * 17 + 3)));
        pan.vz = 3.6 * hashDet(pan.id * 29 + 5);
        pan.wx = 3.8 * hashDet(pan.id * 31 + 7);
        pan.wy = 4.2 * hashDet(pan.id * 37 + 11);
        pan.wz = 3.6 * hashDet(pan.id * 41 + 13);
        const int dmat = (pan.group == 5) ? 2 : 0;
        spawnParticle(pan.x, pan.y, pan.z, v_west * 0.50, 1.6, 0.0, 2.4, 2.8, 0.2, 2, 2, pan.id + 400, dmat);
        if (pan.group == 3 || pan.group == 4 || pan.group == 6) {
          spawnParticle(pan.x, pan.y, pan.z, v_west * 0.85, 2.8, 0.0, 0.62, 4.2, pan.scorch, 1, 3, pan.id + 900);
        }
      }
    } else if (!pan.grounded) {
      pan.vx += (wx * 0.24 - pan.vx) * clampV(dt * 1.30, 0.0, 1.0);
      pan.vy -= kGravity * 0.82 * dt;
      pan.x += pan.vx * dt;
      pan.y += pan.vy * dt;
      pan.z += pan.vz * dt;
      pan.rx += pan.wx * dt;
      pan.ry += pan.wy * dt;
      pan.rz += pan.wz * dt;
      if (pan.y <= 0.30) {
        pan.y = 0.30;
        pan.vy *= -0.18;
        pan.vx *= 0.48;
        pan.vz *= 0.48;
        pan.wx *= 0.42; pan.wy *= 0.42; pan.wz *= 0.42;
        if (std::abs(pan.vy) < 0.42 && std::hypot(pan.vx, pan.vz) < 0.80) {
          pan.grounded = true;
          pan.vy = 0.0;
        }
      }
    }
    if (pan.detached) {
      ++stripped_cnt;
      if (pan.group == 3 || pan.group == 4 || pan.group == 6) ++timber_lost;
    }
  }

  // Steel Industrial Hall #1 heavy portal frame dynamic sway
  {
    double p_h = 0.0, q_h = 0.0, wx_h = 0.0;
    sampleWaveAtX(28.0, blast_age_s_, p_h, q_h, wx_h);
    const double target_sway = clampV(q_h * 0.0022, -0.06, 0.19) / cfg_.structural_strength;
    hall_frame_sway_vel_ += (28.0 * (target_sway - hall_frame_sway_rad_) - 3.6 * hall_frame_sway_vel_) * dt;
    hall_frame_sway_rad_ = clampV(hall_frame_sway_rad_ + hall_frame_sway_vel_ * dt, -0.08, 0.24);
  }

  // Heavy Rail Tank Car on East spur — derails & rolls sideways/Westward at high drag pressure!
  {
    double p_tc = 0.0, q_tc = 0.0, wx_tc = 0.0;
    sampleWaveAtX(tank_car_.x, blast_age_s_, p_tc, q_tc, wx_tc);
    const double p_derail = 28.0 * cfg_.structural_strength;
    if (!tank_car_.derailed && (p_tc + 0.8 * q_tc) >= p_derail) {
      tank_car_.derailed = true;
      tank_car_.vx = clampV(wx_tc * 0.075 - 2.4, -9.5, -2.0);
      tank_car_.vz = -1.6;
      tank_car_.roll_vel = 2.1;
      spawnParticle(tank_car_.x, 1.0, tank_car_.z, tank_car_.vx, 2.2, -1.0, 2.2, 3.0, 0.1, 2, 8, 7700, 0);
    }
    if (tank_car_.derailed) {
      tank_car_.vx *= std::exp(-1.4 * dt);
      tank_car_.vz *= std::exp(-1.4 * dt);
      tank_car_.x += tank_car_.vx * dt;
      tank_car_.z += tank_car_.vz * dt;
      if (tank_car_.roll_rad < 1.48) {
        tank_car_.roll_vel += (3.8 * std::sin(std::max(0.15, tank_car_.roll_rad)) - 1.1 * tank_car_.roll_vel) * dt;
        tank_car_.roll_rad = std::min(1.48, tank_car_.roll_rad + tank_car_.roll_vel * dt);
        tank_car_.yaw_rad = std::min(0.28, tank_car_.yaw_rad + 0.35 * dt);
      }
      tank_car_.y = 1.85 - 0.36 * std::sin(tank_car_.roll_rad);
    }
  }

  // 2. Step ALL ~260 Individual Brick Blocks, Hollow Chimney Arcs, Exterior Wall Panels, Balconies & Slabs!
  int masonry_broken = 0;
  int chimney_fallen = 0;
  int chimney_total = 0;
  int workshop_fallen = 0;
  int apt_panels_blown = 0;
  int apt_slabs_collapsed = 0;

  // Track cascading support loss on chimney tiers & apartment floor slabs
  int chim_tier_broken[12] = {};
  bool apt_slab_failed[4][5] = {};
  for (const auto& m : masonry_) {
    if (m.kind == 0) {
      ++chimney_total;
      if (m.failed && m.section >= 0 && m.section < 12) ++chim_tier_broken[m.section];
    } else if (m.kind == 3 && m.failed && m.section >= 0 && m.section < 4 && m.floor >= 0 && m.floor < 5) {
      apt_slab_failed[m.section][m.floor] = true;
    }
  }

  for (auto& blk : masonry_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(blk.x, blast_age_s_, p_kpa, q_kpa, wx);

    if (!blk.failed) {
      const double p_eff = std::max(0.0, p_kpa) * blk.reflected_mul + 0.65 * std::max(0.0, q_kpa);
      blk.damage = std::max(blk.damage, clampV(p_eff / std::max(1.0, blk.fail_p_kpa), 0.0, 1.0));
      bool support_lost = false;
      if (blk.kind == 0 && blk.section >= 4 && chim_tier_broken[blk.section - 1] >= 2) {
        support_lost = true;  // Hollow masonry ring loses lower arc support -> shatters into bricks!
      }
      if (blk.kind == 3 && blk.floor > 0 && apt_slab_failed[blk.section][blk.floor - 1]) {
        support_lost = true;  // Progressive pancake collapse of upper floor slabs!
      }
      if ((blk.kind == 2 || blk.kind == 4) && apt_slab_failed[blk.section][blk.floor]) {
        support_lost = true;  // Exterior panels & balconies fall if their floor slab collapses!
      }

      if (p_eff >= blk.fail_p_kpa || support_lost) {
        blk.failed = true;
        if (blk.kind == 0 && blk.section >= 3) chimney_cracked_ = true;

        // Material-specific realistic launch kinematics!
        if (blk.kind == 0) {
          // Hollow chimney masonry arc: peels outward & Westward in a shattering arc, spraying red bricks!
          const double lever = 0.25 + 0.14 * std::max(0, blk.section - 3);
          const double radial_x = blk.x - 22.0;
          const double radial_z = blk.z - 12.5;
          blk.vx = clampV(wx * 0.095 * lever - 2.2 * lever + radial_x * 1.6, -20.0, 3.0);
          blk.vy = -0.25 + 1.4 * hashDet(blk.id * 17 + 1);
          blk.vz = radial_z * 2.2 + 1.8 * hashDet(blk.id * 23 + 3);
          blk.wx = 2.6 * hashDet(blk.id * 19 + 5);
          blk.wy = 3.0 * hashDet(blk.id * 29 + 7);
          blk.wz = 2.4 + 1.8 * std::abs(hashDet(blk.id * 31));
          // Spray individual red bricks (kind 6) + red brick dust (dust_mat 1)!
          spawnParticle(blk.x, blk.y, blk.z, blk.vx * 1.15, 1.8, blk.vz, 0.95, 4.4, 0.15, 6, 3, blk.id + 1100);
          spawnParticle(blk.x, blk.y, blk.z, blk.vx * 0.55, 2.2, blk.vz * 0.4, 3.2, 4.2, 0.1, 2, 2, blk.id + 1200, 1);
        } else if (blk.kind == 1 || blk.kind == 5 || blk.kind == 6) {
          // Staggered brick workshop / stove chimney / plinth wall block: bursts Westward + showers loose bricks!
          const double v_west = clampV(wx * 0.16 - 4.5, -26.0, -3.5);
          blk.vx = v_west + 2.8 * hashDet(blk.id * 13 + 1);
          blk.vy = 0.8 + 2.4 * std::abs(hashDet(blk.id * 17 + 3));
          blk.vz = 3.2 * hashDet(blk.id * 23 + 5);
          blk.wx = 4.2 * hashDet(blk.id * 29 + 7);
          blk.wy = 4.6 * hashDet(blk.id * 31 + 11);
          blk.wz = 4.0 * hashDet(blk.id * 37 + 13);
          spawnParticle(blk.x, blk.y, blk.z, v_west * 1.12, 2.0, 0.0, 0.90, 4.4, 0.1, 6, 2, blk.id + 1400);
          spawnParticle(blk.x, blk.y, blk.z, v_west * 0.45, 1.8, 0.0, 2.8, 3.8, 0.1, 2, 2, blk.id + 1500, 1);
        } else {
          // Apartment exterior precast wall panel (2), floor slab (3), or balcony slab (4):
          // Heavy concrete chunks & grey concrete pulverization dust!
          const bool heavy_slab = (blk.kind == 3);
          const double v_west = clampV(wx * (heavy_slab ? 0.055 : 0.15) - (heavy_slab ? 1.8 : 4.2), -24.0, -1.5);
          blk.vx = v_west;
          blk.vy = heavy_slab ? -0.4 : (0.6 + 2.0 * std::abs(hashDet(blk.id * 17 + 1)));
          blk.vz = (blk.kind == 4 ? 3.5 : 2.2 * hashDet(blk.id * 23 + 3));
          blk.wx = (heavy_slab ? 0.45 : 2.8) * hashDet(blk.id * 19 + 5);
          blk.wy = (heavy_slab ? 0.35 : 2.6) * hashDet(blk.id * 29 + 7);
          blk.wz = (heavy_slab ? 0.65 : 2.4) * (0.6 + 0.5 * std::abs(hashDet(blk.id * 31)));
          // Concrete rubble chunks (kind 7) + grey concrete dust (dust_mat 2)!
          spawnParticle(blk.x, blk.y, blk.z, v_west * 1.10, 1.6, blk.vz * 0.6, 1.0, 4.5, 0.05, 7, 3, blk.id + 1700);
          spawnParticle(blk.x, blk.y, blk.z, v_west * 0.45, 2.0, blk.vz * 0.4, 3.4, 4.4, 0.05, 2, 3, blk.id + 1800, 2);
        }
      }
    } else if (!blk.grounded) {
      blk.vx += (wx * 0.08 - blk.vx) * clampV(dt * 0.45, 0.0, 1.0);
      blk.vy -= kGravity * dt;
      blk.x += blk.vx * dt;
      blk.y += blk.vy * dt;
      blk.z += blk.vz * dt;
      blk.rx += blk.wx * dt;
      blk.ry += blk.wy * dt;
      blk.rz += blk.wz * dt;
      const double floor_y = std::max(0.24, std::min(blk.hy, 0.55));
      if (blk.y <= floor_y) {
        blk.y = floor_y;
        blk.vy *= -0.15;
        blk.vx *= 0.40;
        blk.vz *= 0.40;
        blk.wx *= 0.35; blk.wy *= 0.35; blk.wz *= 0.35;
        if (std::abs(blk.vy) < 0.35 && std::hypot(blk.vx, blk.vz) < 0.65) {
          blk.grounded = true;
          blk.vy = 0.0;
          const int dmat = (blk.kind == 0 || blk.kind == 1 || blk.kind == 5 || blk.kind == 6) ? 1 : 2;
          spawnParticle(blk.x, floor_y + 0.3, blk.z, -2.0, 2.0, 0.0, 2.6, 3.2, 0.1, 2, 2, blk.id + 2100, dmat);
        }
      }
    }

    if (blk.failed) {
      ++masonry_broken;
      if (blk.kind == 0) ++chimney_fallen;
      else if (blk.kind == 1) ++workshop_fallen;
      else if (blk.kind == 2 || blk.kind == 4) ++apt_panels_blown;
      else if (blk.kind == 3) ++apt_slabs_collapsed;
    }
  }

  // 3. Step 55 Architectural Windows (Sequential East->West Blowout!)
  int win_broken = 0;
  for (auto& w : windows_) {
    if (!w.shattered) {
      double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
      sampleWaveAtX(w.x, blast_age_s_, p_kpa, q_kpa, wx);
      const double refl = (w.normal_x > 0.5) ? 2.15 : 1.05;
      if (std::abs(p_kpa) * refl >= w.fail_p_kpa) {
        w.shattered = true;
        const double dir_x = (p_kpa >= 0.0) ? -1.0 : +1.0;
        const double v_gl = clampV(std::abs(wx) * 0.20 + 6.5, 6.0, 28.0) * dir_x;
        spawnParticle(w.x, w.y, w.z + (w.normal_x == 0.0 ? 0.35 : 0.0), v_gl, 1.8,
                      (w.normal_x == 0.0 ? 2.6 : 0.0), 0.34, 3.4, 0.0, 3, 4, w.id + 2400);
      }
    }
    if (w.shattered) ++win_broken;
  }

  // 4. Step 2 Steel Chemical Silos (East-face inward buckling + West lean)
  for (auto& s : silos_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(s.x, blast_age_s_, p_kpa, q_kpa, wx);
    const double p_buckle = 16.0 * cfg_.structural_strength;
    if (p_kpa > p_buckle) {
      const double target_dent = clampV((p_kpa - p_buckle) / 48.0, 0.0, 0.92);
      s.dent_east = std::max(s.dent_east, s.dent_east + (target_dent - s.dent_east) * clampV(dt * 4.5, 0.0, 1.0));
      const double target_tilt = clampV((p_kpa - p_buckle) / 145.0, 0.0, 0.38);
      s.tilt_west_rad = std::max(s.tilt_west_rad, s.tilt_west_rad + (target_tilt - s.tilt_west_rad) * clampV(dt * 2.8, 0.0, 1.0));
    }
    s.scorch = std::max(s.scorch, thermal_flash * 0.35);
  }

  // 5. Step Open 4-Leg HV Lattice Pylon & 8 Boulevard Streetlamps
  for (std::size_t pi = 0; pi < poles_.size(); ++pi) {
    auto& pl = poles_[pi];
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(pl.x, blast_age_s_, p_kpa, q_kpa, wx);
    const double target_b = clampV((q_kpa / (pl.kind == 0 ? 46.0 : 28.0)) / cfg_.structural_strength, 0.0, pl.kind == 0 ? 0.62 : 0.78);
    if (target_b > pl.bend_rad) pl.bend_rad += (target_b - pl.bend_rad) * clampV(dt * 5.2, 0.0, 1.0);
    if (pl.kind == 0 && !pl.sparked && p_kpa > 14.0) {
      pl.sparked = true;
      spawnParticle(pl.x, 16.5, pl.z, -8.0, 3.5, 0.0, 1.2, 1.6, 0.0, 5, 16, 3100);
    }
  }

  // 6. Step 16 Genuine DriveSim High+ CC0 GLB Trees
  int trees_snapped = 0;
  for (auto& tr : trees_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(tr.x, blast_age_s_, p_kpa, q_kpa, wx);
    const double u_abs = std::abs(wx);
    const double u_west = -wx;
    tr.cur_wind_ms = u_west;
    if (thermal_flash > 0.25 && tr.x > -20.0) {
      const double prox = clampV((tr.x + 25.0) / 75.0, 0.15, 1.0);
      tr.scorch = std::min(0.85, tr.scorch + thermal_flash * prox * 0.55 * dt);
    }
    if (u_abs > 28.0 && tr.leaf_keep > 0.08) {
      const double old_l = tr.leaf_keep;
      const double rate = clampV((u_abs - 28.0) / 68.0 * 1.45, 0.0, 3.4);
      tr.leaf_keep = std::max(0.08, tr.leaf_keep - rate * dt);
      if ((old_l - tr.leaf_keep) > 0.004) {
        const int nl = std::max(2, std::min(7, static_cast<int>((old_l - tr.leaf_keep) * 240.0)));
        spawnParticle(tr.x - 1.2, tr.height_m * 0.65, tr.z, wx * 0.30, 2.2, 0.0, 0.34, 4.0, tr.scorch, 0, nl, tr.id + 4000);
      }
    }
    if (tr.species != TreeSpeciesKind::Shrub && u_abs > 52.0 && tr.branch_keep > 0.18) {
      const double rate_b = clampV((u_abs - 52.0) / 88.0 * 1.2, 0.0, 2.4);
      tr.branch_keep = std::max(0.18, tr.branch_keep - rate_b * dt);
      tr.leaf_keep = std::min(tr.leaf_keep, clampV(tr.branch_keep * 0.95, 0.08, 1.0));
      const int target_lost = static_cast<int>(std::floor((1.0 - tr.branch_keep) * 6.0));
      if (target_lost > tr.branches_lost) {
        const int n_new = std::min(2, target_lost - tr.branches_lost);
        tr.branches_lost += n_new;
        spawnTreeBranch(tr, wx, n_new);
      }
    }
    tr.flutter_amp += (clampV(u_abs / 62.0, 0.0, 1.5) - tr.flutter_amp) * clampV(dt * 10.0, 0.0, 1.0);

    if (tr.failure != TreeFailureState::SnappedMidTrunk) {
      const double area = 2.0 * tr.crown_radius_m * tr.height_m * 0.62 * (0.34 + 0.66 * tr.leaf_keep);
      const double p_drag_pa = (std::max(0.0, q_kpa) + 0.18 * std::max(0.0, p_kpa)) * 1000.0;
      const double f_drag = p_drag_pa * 0.92 * area * (u_west >= 0.0 ? 1.0 : -0.35);
      const double m_wind = f_drag * tr.height_m * 0.56;
      const double m_mor = TreeBlastWave3DSolver::analyticalTimberMorMomentKnm(tr.trunk_diam_m, 56.0) * 1000.0 * 1.15 * cfg_.structural_strength;
      const double k_rot = m_mor * 2.4;
      const double j_rot = std::max(1200.0, 210.0 * tr.height_m * tr.height_m);
      const double acc = (m_wind - k_rot * tr.bend_rad - 0.18 * std::sqrt(k_rot * j_rot) * tr.bend_vel) / j_rot;
      tr.bend_vel += acc * dt;
      tr.bend_rad = clampV(tr.bend_rad + tr.bend_vel * dt, -1.15, 1.25);
      tr.crown_whip_rad = clampV(tr.bend_rad * 0.55 + tr.bend_vel * 0.12, -0.75, 0.85);
      if (std::abs(tr.bend_rad) > 0.14) tr.failure = TreeFailureState::WhippedPlasticLean;

      if (tr.species != TreeSpeciesKind::Shrub && m_wind > m_mor && tr.bend_rad > 0.30) {
        tr.failure = TreeFailureState::SnappedMidTrunk;
        const double snap_y = tr.height_m * tr.snap_height_norm;
        tr.upper_x = tr.x - std::sin(tr.bend_rad) * snap_y * 0.45;
        tr.upper_y = 0.0;
        tr.upper_z = tr.z;
        tr.upper_vx = clampV(wx * 0.12 - 4.5, -18.0, -4.5);
        tr.upper_vy = 2.4;
        tr.upper_vz = 1.8 * hashDet(tr.id * 37 + 3);
        tr.upper_rz = tr.bend_rad;
        tr.upper_wz = 2.2;
        tr.bend_rad *= 0.32;
        tr.bend_vel *= -0.5;
        spawnParticle(tr.x, snap_y, tr.z, wx * 0.25 - 4.0, 3.8, 0.0, 0.65, 4.8, tr.scorch, 1, 12, tr.id + 5000);
        spawnParticle(tr.x, snap_y, tr.z, wx * 0.28 - 4.0, 3.2, 0.0, 0.68, 5.0, tr.scorch, 4, 9, tr.id + 6000);
        spawnTreeBranch(tr, wx, 2);
        spawnParticle(tr.x - 1.0, tr.height_m * 0.65, tr.z, wx * 0.32, 3.0, 0.0, 0.36, 4.2, tr.scorch, 0, 12, tr.id + 7000);
      }
    } else {
      ++trees_snapped;
      tr.bend_rad *= std::exp(-5.0 * dt);
      if (!tr.upper_grounded) {
        tr.upper_vy -= kGravity * dt;
        tr.upper_x += tr.upper_vx * dt;
        tr.upper_y += tr.upper_vy * dt;
        tr.upper_z += tr.upper_vz * dt;
        tr.upper_rz += tr.upper_wz * dt;
        if (tr.upper_y <= -tr.height_m * tr.snap_height_norm + 0.6) {
          tr.upper_y = -tr.height_m * tr.snap_height_norm + 0.6;
          tr.upper_vy = 0.0;
          tr.upper_vx *= 0.4;
          tr.upper_wz *= 0.3;
          tr.upper_grounded = true;
        }
      }
    }
  }

  // 7. Step Torn Forked Tree Branches
  for (auto& br : branches_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(br.x, blast_age_s_, p_kpa, q_kpa, wx);
    if (!br.grounded) {
      br.vx += (wx * 0.22 - br.vx) * clampV(dt * 1.15, 0.0, 1.0);
      br.vy -= kGravity * 0.86 * dt;
      br.x += br.vx * dt; br.y += br.vy * dt; br.z += br.vz * dt;
      br.rx += br.wx * dt; br.ry += br.wy * dt; br.rz += br.wz * dt;
      if (std::abs(wx) > 45.0 && br.leaf_frac > 0.14) br.leaf_frac = std::max(0.14, br.leaf_frac - 0.6 * dt);
      if (br.y <= 0.26) {
        br.y = 0.26; br.vy *= -0.20; br.vx *= 0.50; br.vz *= 0.50;
        if (std::abs(br.vy) < 0.4 && std::hypot(br.vx, br.vz) < 0.8) { br.grounded = true; br.vy = 0.0; }
      }
    }
  }

  // 8. Step 3D Debris Particles (leaves, splinters, multi-color dust, glass, dark bark, individual bricks & concrete chunks!)
  int n_leaves = 0, n_spl = 0, n_bark = 0, n_glass = 0, n_bricks = 0, n_conc = 0;
  for (std::size_t i = 0; i < particles_.size();) {
    auto& p = particles_[i];
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) {
      particles_.erase(particles_.begin() + static_cast<std::ptrdiff_t>(i));
      continue;
    }
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(p.x, blast_age_s_, p_kpa, q_kpa, wx);
    if (p.kind == 0) {
      p.vx += (wx * 0.38 - p.vx) * clampV(dt * 2.6, 0.0, 1.0);
      p.vy += (-2.0 + 1.6 * std::sin(sim_time_s_ * 7.2 + p.rx)) * dt;
      p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
      p.rx += p.wx * dt; p.ry += p.wy * dt; p.rz += p.wz * dt;
      if (p.y < 0.08) { p.y = 0.08; p.vx *= 0.65; p.vz *= 0.65; p.vy = 0.0; }
      ++n_leaves;
    } else if (p.kind == 1 || p.kind == 3 || p.kind == 4 || p.kind == 6 || p.kind == 7) {
      const double dk = (p.kind == 4) ? 1.5 : ((p.kind == 3) ? 1.2 : ((p.kind == 6 || p.kind == 7) ? 0.35 : 0.75));
      p.vx += (wx * (p.kind >= 6 ? 0.14 : 0.25) - p.vx) * clampV(dt * dk, 0.0, 1.0);
      p.vy -= kGravity * (p.kind == 4 ? 0.78 : 0.98) * dt;
      p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
      p.rx += p.wx * dt; p.ry += p.wy * dt; p.rz += p.wz * dt;
      if (p.y < 0.12) { p.y = 0.12; p.vy *= -0.18; p.vx *= 0.45; p.vz *= 0.45; p.wx *= 0.4; p.wz *= 0.4; }
      if (p.kind == 1) ++n_spl;
      else if (p.kind == 3) ++n_glass;
      else if (p.kind == 4) ++n_bark;
      else if (p.kind == 6) ++n_bricks;
      else ++n_conc;
    } else {
      p.vx += (wx * 0.16 - p.vx) * clampV(dt * 0.85, 0.0, 1.0);
      p.vy += (p.kind == 5 ? -4.5 : 1.35) * dt;
      p.x += p.vx * dt; p.y = std::max(0.15, p.y + p.vy * dt); p.z += p.vz * dt;
      if (p.kind == 2) p.scale += 1.35 * dt;
    }
    ++i;
  }

  // 9. Populate Engineering Telemetry Summary
  const double p_east = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, std::max(24.0, cfg_.east_standoff_m - 42.0), cfg_.hob_m);
  const double p_west = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, std::max(24.0, cfg_.east_standoff_m + 36.0), cfg_.hob_m);
  const double p_at_front = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, std::max(24.0, cfg_.east_standoff_m - clampV(wavefront_x_m_, -55.0, 55.0)), cfg_.hob_m);

  summary_.sim_time_s = sim_time_s_;
  summary_.blast_age_s = blast_age_s_;
  summary_.wavefront_x_m = wavefront_x_m_;
  summary_.wavefront_mach = detonated_ ? std::sqrt(1.0 + 0.8571428 * (p_at_front / kP0Kpa)) : 1.0;
  summary_.east_peak_p_kpa = p_east;
  summary_.west_peak_p_kpa = p_west;
  summary_.peak_wind_west_ms = peak_wind_west_seen_;
  summary_.peak_suction_east_ms = peak_suction_east_seen_;
  summary_.thermal_flash = thermal_flash;
  summary_.hall_frame_sway_rad = hall_frame_sway_rad_;
  summary_.panels_total = static_cast<int>(panels_.size());
  summary_.panels_stripped = stripped_cnt;
  summary_.masonry_total = static_cast<int>(masonry_.size());
  summary_.masonry_broken = masonry_broken;
  summary_.chimney_bricks_fallen = chimney_fallen;
  summary_.chimney_bricks_total = chimney_total;
  summary_.workshop_bricks_fallen = workshop_fallen;
  summary_.windows_total = static_cast<int>(windows_.size());
  summary_.windows_shattered = win_broken;
  summary_.apt_panels_blown = apt_panels_blown;
  summary_.apt_slabs_collapsed = apt_slabs_collapsed;
  summary_.timber_pieces_lost = timber_lost;
  summary_.flying_bricks = n_bricks;
  summary_.flying_concrete = n_conc;
  summary_.trees_total = static_cast<int>(trees_.size());
  summary_.trees_snapped = trees_snapped;
  summary_.torn_branches = static_cast<int>(branches_.size());
  summary_.bark_shards = n_bark;
  summary_.wood_splinters = n_spl;
  summary_.glass_shards = n_glass;
  summary_.airborne_leaves = n_leaves;
  summary_.tank_car_derailed = tank_car_.derailed;

  if (!detonated_) {
    summary_.blast_phase = 0;
    summary_.status_label = "DISTRICT ARMED — LAUNCH EAST BLAST WAVE";
  } else if (wavefront_x_m_ > 50.0) {
    summary_.blast_phase = 1;
    summary_.status_label = "EAST THERMAL FLASH -> MACH FRONT ENTERING";
  } else if (wavefront_x_m_ > -58.0) {
    summary_.blast_phase = 2;
    summary_.status_label = "EAST -> WEST SUPERSONIC MACH WAVE SWEEPING DISTRICT";
  } else if (peak_suction_east_seen_ > 8.0 && blast_age_s_ < 4.8) {
    summary_.blast_phase = 3;
    summary_.status_label = "NEGATIVE PHASE SUCTION — REVERSE WIND BACK EAST";
  } else {
    summary_.blast_phase = 4;
    summary_.status_label = "POST-BLAST BRICK & PANEL COLLAPSE SETTLING";
  }

  return summary_;
}

std::string UrbanBlastWave3DSolver::statusJson() const {
  char buf[860];
  std::snprintf(
      buf, sizeof(buf),
      "{\"preset\":\"%s\",\"t\":%.3f,\"fx\":%.1f,\"mach\":%.2f,\"pe\":%.1f,\"pw\":%.1f,"
      "\"uw\":%.1f,\"ue\":%.1f,\"ptot\":%d,\"pstr\":%d,\"mtot\":%d,\"mbrk\":%d,"
      "\"chim\":%d,\"ctot\":%d,\"wshop\":%d,\"wtot\":%d,\"wbrk\":%d,"
      "\"aptp\":%d,\"apts\":%d,\"timb\":%d,\"fbrk\":%d,\"fcon\":%d,\"tank\":%d,"
      "\"ttot\":%d,\"tsnap\":%d,\"brn\":%d,\"bark\":%d,\"spl\":%d,"
      "\"gls\":%d,\"lvs\":%d,\"ph\":%d,\"st\":\"%s\"}",
      urbanBlastPresetLabel(cfg_.preset), summary_.blast_age_s, summary_.wavefront_x_m,
      summary_.wavefront_mach, summary_.east_peak_p_kpa, summary_.west_peak_p_kpa,
      summary_.peak_wind_west_ms, summary_.peak_suction_east_ms,
      summary_.panels_total, summary_.panels_stripped, summary_.masonry_total, summary_.masonry_broken,
      summary_.chimney_bricks_fallen, summary_.chimney_bricks_total, summary_.workshop_bricks_fallen,
      summary_.windows_total, summary_.windows_shattered,
      summary_.apt_panels_blown, summary_.apt_slabs_collapsed, summary_.timber_pieces_lost,
      summary_.flying_bricks, summary_.flying_concrete, summary_.tank_car_derailed ? 1 : 0,
      summary_.trees_total, summary_.trees_snapped,
      summary_.torn_branches, summary_.bark_shards, summary_.wood_splinters,
      summary_.glass_shards, summary_.airborne_leaves,
      summary_.blast_phase, summary_.status_label.c_str());
  return buf;
}

}  // namespace ms

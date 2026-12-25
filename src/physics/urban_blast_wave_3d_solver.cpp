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
  return static_cast<double>(x & 0xFFFFu) / 32768.0 - 1.0;  // [-1, +1]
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
  summary_.windows_total = static_cast<int>(windows_.size());
  summary_.trees_total = static_cast<int>(trees_.size());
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
  // Smooth cinematic visual wave velocity (56..86 m/s) while driving exact Rankine-Hugoniot physics forces!
  visual_wave_speed_ms_ = clampV(44.0 + 26.0 * (mach_e - 1.0), 50.0, 88.0);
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
  chimney_snapped_ = false;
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

  // ============================================================================================
  // 1. STEEL PORTAL-FRAME INDUSTRIAL HALL #1 (EAST: x in [+16, +40], z in [-21, -7], H = 9.0 m)
  //    Heavy I-beam steel frame + overhead yellow bridge crane stay upright while 32 corrugated
  //    cladding panels rip off violently Westward ("shed stripping")!
  // ============================================================================================
  // East windward gable corrugated wall (6 sheets — take full reflected shock!)
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      addPanel(0, 40.05, 2.25 + row * 4.5, -18.6 + col * 4.6, 0.07, 2.20, 2.25,
               0.0, 0.0, 0.0, 11.5 + 1.8 * row, 2.25);
    }
  }
  // South & North corrugated side walls (6 bays x 2 sides = 12 sheets)
  for (int bx = 0; bx < 6; ++bx) {
    const double cx = 18.0 + bx * 4.0;
    addPanel(0, cx, 4.4, -6.95, 1.96, 4.35, 0.07, 0.0, 0.0, 0.0, 15.0 + 1.0 * (5 - bx), 1.15);
    addPanel(0, cx, 4.4, -21.05, 1.96, 4.35, 0.07, 0.0, 0.0, 0.0, 15.5 + 1.0 * (5 - bx), 1.15);
  }
  // West leeward gable sheets (4 sheets — blow outward Westward from internal pressure!)
  for (int col = 0; col < 2; ++col) {
    for (int row = 0; row < 2; ++row) {
      addPanel(0, 15.95, 2.25 + row * 4.5, -17.4 + col * 6.8, 0.07, 2.20, 3.30,
               0.0, 0.0, 0.0, 17.0, 0.90);
    }
  }
  // Pitched corrugated steel roof sheets (6 bays x 2 slopes = 12 sheets — peel upward by suction!)
  for (int bx = 0; bx < 6; ++bx) {
    const double cx = 18.0 + bx * 4.0;
    addPanel(1, cx, 9.75, -10.5, 1.96, 0.07, 3.65,  0.22, 0.0, 0.0, 12.5 + 1.2 * (5 - bx), 1.30);
    addPanel(1, cx, 9.75, -17.5, 1.96, 0.07, 3.65, -0.22, 0.0, 0.0, 12.8 + 1.2 * (5 - bx), 1.30);
  }
  // Industrial hall upper clerestory windows along South facade (6 glass panes)
  int wid = 0;
  for (int bx = 0; bx < 6; ++bx) {
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 1;
    w.section = bx;
    w.floor = 1;
    w.x = 18.0 + bx * 4.0;
    w.y = 7.4;
    w.z = -6.88;
    w.w = 2.6;
    w.h = 1.35;
    w.yaw_rad = 0.0;
    w.normal_x = 0.0;
    w.fail_p_kpa = 7.5 * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // ============================================================================================
  // 2. INDUSTRIAL SMOKESTACK (26 m, 8 MASONRY RINGS at x=+22, z=+12.5),
  //    BRICK WORKSHOP #2 (x in [+10, +28], z in [+17, +28]) & 2 STEEL CHEMICAL SILOS (x=+34)
  // ============================================================================================
  int mid = 0;
  // 8 stacked tapered chimney rings (each 3.25 m tall -> 26.0 m total)
  for (int ri = 0; ri < 8; ++ri) {
    UrbanMasonryBlock3D blk{};
    blk.id = mid++;
    blk.kind = 0;  // ChimneyRing
    blk.section = ri;
    blk.floor = ri;
    const double rad = 1.65 - 0.095 * ri;
    blk.hx = rad; blk.hy = 1.625; blk.hz = rad;
    blk.x = 22.0;
    blk.y = 1.625 + ri * 3.25;
    blk.z = 12.5;
    // Lower 2 pedestal rings are heavily reinforced; rings 2..7 snap at ~1/3 height!
    blk.fail_p_kpa = (ri < 2 ? 120.0 : (21.5 + 1.5 * ri)) * cfg_.structural_strength;
    masonry_.push_back(blk);
  }

  // 2 Tall Cylindrical Steel Chemical Silos at East factory yard (x=+34, z=+12 & z=+20.5)
  silos_.push_back({34.0, 12.0, 3.1, 13.0, 0.0, 0.0, 0.0});
  silos_.push_back({34.5, 20.5, 2.8, 11.5, 0.0, 0.0, 0.0});

  // Brick Workshop #2 (x in [+10, +26], z in [+18, +28], H = 7.2 m): 8 roof sheets + 8 upper brick wall blocks + 6 windows
  for (int bx = 0; bx < 4; ++bx) {
    const double cx = 12.0 + bx * 4.0;
    addPanel(2, cx, 7.65, 20.5, 1.98, 0.08, 2.65, -0.18, 0.0, 0.0, 16.5, 1.25);
    addPanel(2, cx, 7.65, 25.5, 1.98, 0.08, 2.65,  0.18, 0.0, 0.0, 16.8, 1.25);
  }
  for (int k = 0; k < 8; ++k) {
    UrbanMasonryBlock3D blk{};
    blk.id = mid++;
    blk.kind = 1;  // BrickWorkshopBlock (East gable & upper parapet blocks)
    blk.section = k;
    blk.floor = (k < 4) ? 1 : 0;
    const bool east_gable = (k < 4);
    blk.hx = east_gable ? 0.25 : 2.0;
    blk.hy = 1.65;
    blk.hz = east_gable ? 2.4 : 0.25;
    blk.x = east_gable ? 26.0 : (12.0 + (k - 4) * 4.0);
    blk.y = east_gable ? (2.0 + (k % 2) * 3.4) : 5.4;
    blk.z = east_gable ? (20.5 + (k / 2) * 5.0) : 18.0;
    blk.fail_p_kpa = (east_gable ? 28.0 : 34.0) * cfg_.structural_strength;
    masonry_.push_back(blk);
  }
  for (int bx = 0; bx < 4; ++bx) {
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 2;
    w.section = bx;
    w.floor = 0;
    w.x = 12.0 + bx * 4.0;
    w.y = 3.2;
    w.z = 17.88;
    w.w = 2.0;
    w.h = 2.1;
    w.yaw_rad = 0.0;
    w.normal_x = 0.0;
    w.fail_p_kpa = 8.5 * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // ============================================================================================
  // 3. 2-STORY TIMBER SUBURBAN HOUSE (CENTER: x in [-9, +3], z in [+12, +21])
  //    Classic Glasstone & Dolan Survival-Town house: 4 roof panels + 8 wall panels!
  // ============================================================================================
  addPanel(4,  0.0, 7.15, 14.2, 3.05, 0.09, 2.65, -0.42, 0.0, 0.0, 17.5, 1.35);
  addPanel(4, -6.0, 7.15, 14.2, 3.05, 0.09, 2.65, -0.42, 0.0, 0.0, 18.0, 1.35);
  addPanel(4,  0.0, 7.15, 18.8, 3.05, 0.09, 2.65,  0.42, 0.0, 0.0, 17.5, 1.35);
  addPanel(4, -6.0, 7.15, 18.8, 3.05, 0.09, 2.65,  0.42, 0.0, 0.0, 18.0, 1.35);
  // East windward timber walls (2 floors)
  addPanel(3,  3.0, 1.65, 16.5, 0.12, 1.60, 4.45, 0.0, 0.0, 0.0, 19.0, 2.20);
  addPanel(3,  3.0, 4.85, 16.5, 0.12, 1.60, 4.45, 0.0, 0.0, 0.0, 18.5, 2.20);
  // North/South timber walls (4 panels)
  addPanel(3,  0.0, 3.25, 12.0, 2.95, 3.15, 0.12, 0.0, 0.0, 0.0, 22.0, 1.25);
  addPanel(3, -6.0, 3.25, 12.0, 2.95, 3.15, 0.12, 0.0, 0.0, 0.0, 22.5, 1.25);
  addPanel(3,  0.0, 3.25, 21.0, 2.95, 3.15, 0.12, 0.0, 0.0, 0.0, 22.0, 1.25);
  addPanel(3, -6.0, 3.25, 21.0, 2.95, 3.15, 0.12, 0.0, 0.0, 0.0, 22.5, 1.25);
  // West leeward walls (2 panels)
  addPanel(3, -9.0, 1.65, 16.5, 0.12, 1.60, 4.45, 0.0, 0.0, 0.0, 23.0, 1.00);
  addPanel(3, -9.0, 4.85, 16.5, 0.12, 1.60, 4.45, 0.0, 0.0, 0.0, 23.0, 1.00);

  // ============================================================================================
  // 4. 5-STORY RESIDENTIAL APARTMENT BLOCK (CENTER-WEST: x in [-32, -4], z in [-21, -9], H = 16.0 m)
  //    4 Sections (sec 0=West .. sec 3=East) x 5 Floors = 20 structural RC bay cells
  //    + 40 individual glass windows + 8 roof parapet/deck slabs!
  // ============================================================================================
  for (int sec = 0; sec < 4; ++sec) {
    const double sx = -28.5 + sec * 7.0;  // sec 0=-28.5, 1=-21.5, 2=-14.5, 3=-7.5 (Easternmost!)
    // Roof deck & parapet slab per section (rips off at ~26-34 kPa)
    addPanel(5, sx, 16.15, -15.0, 3.45, 0.18, 5.95, 0.0, 0.0, 0.0, 26.0 + (3 - sec) * 3.5, 1.35);

    for (int fl = 0; fl < 5; ++fl) {
      UrbanMasonryBlock3D cell{};
      cell.id = mid++;
      cell.kind = 2;  // ApartmentBayCell
      cell.section = sec;
      cell.floor = fl;
      cell.hx = 3.46;
      cell.hy = 1.56;
      cell.hz = 5.95;
      cell.x = sx;
      cell.y = 1.60 + fl * 3.16;
      cell.z = -15.0;
      // Easternmost section (sec==3) receives direct reflected blast pressure; West bays are shielded!
      const double sec_shield = 88.0 + (3 - sec) * 32.0 + (4 - fl) * 4.5;
      cell.fail_p_kpa = sec_shield * cfg_.structural_strength;
      masonry_.push_back(cell);

      // 2 Boulevard-facing South windows per section per floor = 40 windows total!
      for (int wi = 0; wi < 2; ++wi) {
        UrbanWindowPane3D w{};
        w.id = wid++;
        w.building = 0;
        w.section = sec;
        w.floor = fl;
        w.x = sx - 1.55 + wi * 3.10;
        w.y = 1.75 + fl * 3.16;
        w.z = -8.98;
        w.w = 1.65;
        w.h = 1.55;
        w.yaw_rad = 0.0;
        w.normal_x = 0.0;
        w.fail_p_kpa = (6.8 + 0.7 * ((sec + fl + wi) % 4)) * cfg_.structural_strength;
        windows_.push_back(w);
      }
    }
  }
  // 5 East-gable windows on Apartment Block (break FIRST at reflected shock!)
  for (int fl = 0; fl < 5; ++fl) {
    UrbanWindowPane3D w{};
    w.id = wid++;
    w.building = 0;
    w.section = 3;
    w.floor = fl;
    w.x = -3.96;
    w.y = 1.75 + fl * 3.16;
    w.z = -15.0;
    w.w = 2.0;
    w.h = 1.55;
    w.yaw_rad = 0.5 * kPi;
    w.normal_x = 1.0;  // Faces EAST!
    w.fail_p_kpa = (5.5 + 0.5 * fl) * cfg_.structural_strength;
    windows_.push_back(w);
  }

  // ============================================================================================
  // 5. HV LATTICE POWER PYLON (EAST x=+46, z=+14) & 8 GERMAN BOULEVARD STREETLAMPS
  // ============================================================================================
  poles_.push_back({0, 46.5, 14.0, 21.0, 0.0, 0.0, false});
  const double lamp_xs[8] = {42.0, 28.0, 14.0, 0.0, -14.0, -28.0, -40.0, -50.0};
  for (int i = 0; i < 8; ++i) {
    poles_.push_back({1, lamp_xs[i], (i % 2 == 0) ? -4.8 : 4.8, 7.2, 0.0, 0.0, false});
  }

  // ============================================================================================
  // 6. 16 GENUINE DRIVESIM HIGH+ CC0 GLB TREES LINING THE E-W AVENUE & RESIDENTIAL COURTYARD!
  // ============================================================================================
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
    // Blast travels strictly East (+X) -> West (-X)!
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

  // Arrival time at x_m as wavefront sweeps East (+66 m) -> West (-66 m)
  const double t_arr = std::max(0.0, (start_x_m_ - x_m) / std::max(25.0, visual_wave_speed_ms_));
  if (t_blast_s < t_arr) return;

  // Real physical standoff distance from the East detonation point (+east_standoff_m)
  const double r_phys = std::max(24.0, cfg_.east_standoff_m - x_m);
  const double p_so = TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(
      cfg_.yield_tons_tnt * 1000.0, r_phys, cfg_.hob_m);
  const double q_so = TreeBlastWave3DSolver::analyticalRankineDynamicPressureKpa(p_so);
  const double u_peak = (5.0 * p_so / (7.0 * kP0Kpa)) * kC0 /
                        std::sqrt(1.0 + (6.0 * p_so) / (7.0 * kP0Kpa));

  // Visual positive-phase duration scaled proportionally to cube-root yield (~0.75..1.65 s)
  const double w_cube = std::cbrt(std::max(1.0, cfg_.yield_tons_tnt));
  const double t_pos = clampV(0.55 + 0.028 * w_cube, 0.65, 1.55);
  const double tau = (t_blast_s - t_arr) / t_pos;
  const double b = clampV(0.85 + 0.35 * (p_so / kP0Kpa), 0.85, 2.2);

  if (tau <= 1.0) {
    // Friedlander positive overpressure & supersonic Westward (-X) blast wind!
    const double f_p = (1.0 - tau) * std::exp(-b * tau);
    const double f_u = (1.0 - tau) * std::exp(-0.55 * b * tau);
    out_p_kpa = p_so * f_p;
    out_q_kpa = q_so * f_u * f_u;
    out_wind_x_ms = -u_peak * f_u;  // Negative X = blowing WESTWARD!
  } else if (tau <= 2.65) {
    // Authentic Friedlander Negative Phase Suction (wind reverses EASTWARD +X!)
    const double s = (tau - 1.0) / 1.65;
    const double neg = std::sin(kPi * s) * std::exp(-1.15 * s);
    out_p_kpa = -std::min(22.0, 0.24 * p_so) * neg;
    out_q_kpa = -0.14 * q_so * neg;
    out_wind_x_ms = +0.34 * u_peak * neg;  // Positive X = reverse suction back toward EAST!
  }
}

void UrbanBlastWave3DSolver::spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                                           double scale, double life_s, double scorch, int kind,
                                           int count, int seed_base) {
  for (int k = 0; k < count; ++k) {
    if (particles_.size() >= 960) particles_.erase(particles_.begin());
    const int sd = seed_base * 97 + k * 37 + static_cast<int>(sim_time_s_ * 120.0);
    UrbanDebrisParticle3D p{};
    p.x = x + 0.65 * hashDet(sd + 1);
    p.y = std::max(0.25, y + 0.55 * hashDet(sd + 3));
    p.z = z + 0.65 * hashDet(sd + 5);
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

    // Every sheared branch spawns sunlit leaves, pale wood splinters & dark outer bark shards!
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

  // Thermal radiation flash peaks immediately upon detonation before shock sweeps the quarter!
  const double thermal_flash = detonated_ ? std::exp(-std::pow((blast_age_s_ - 0.12) / 0.32, 2.0)) : 0.0;

  // Precursor ground dust wall kicked up right along the Mach shock front!
  if (detonated_ && wavefront_x_m_ > -64.0 && wavefront_x_m_ < 64.0) {
    ++dust_tick_;
    if (dust_tick_ % 2 == 0) {
      const double z_d = hashDet(dust_tick_ * 43 + 7) * 26.0;
      spawnParticle(wavefront_x_m_ + 1.2, 0.8, z_d, -16.0, 2.8, 0.0, 2.6, 2.6, 0.15, 2, 2, dust_tick_);
    }
  }

  // 1. Step 58 Detachable Cladding / Roof / Timber Panels (Steel Hall, Brick Workshop, Timber House, Apt Parapets)
  int stripped_cnt = 0;
  int timber_lost = 0;
  for (auto& pan : panels_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(pan.x, blast_age_s_, p_kpa, q_kpa, wx);
    if (wx < 0.0) peak_wind_west_seen_ = std::max(peak_wind_west_seen_, -wx);
    if (wx > 0.0) peak_suction_east_seen_ = std::max(peak_suction_east_seen_, wx);

    if (thermal_flash > 0.25 && pan.group >= 3) {
      pan.scorch = std::min(0.65, pan.scorch + thermal_flash * 0.45 * dt);
    }

    if (!pan.detached) {
      const double p_eff = std::max(0.0, p_kpa) * pan.reflected_mul + 0.55 * std::max(0.0, q_kpa);
      if (p_eff >= pan.fail_p_kpa) {
        pan.detached = true;
        const double v_west = clampV(wx * 0.28 - 7.5, -40.0, -7.0);
        const bool is_roof = (pan.group == 1 || pan.group == 2 || pan.group == 4 || pan.group == 5);
        pan.vx = v_west;
        pan.vy = is_roof ? (2.8 + 2.6 * std::abs(hashDet(pan.id * 17 + 1)))
                         : (0.8 + 1.8 * std::abs(hashDet(pan.id * 17 + 3)));
        pan.vz = 3.8 * hashDet(pan.id * 29 + 5);
        pan.wx = 3.4 * hashDet(pan.id * 31 + 7);
        pan.wy = 3.8 * hashDet(pan.id * 37 + 11);
        pan.wz = 3.2 * hashDet(pan.id * 41 + 13);
        spawnParticle(pan.x, pan.y, pan.z, v_west * 0.55, 1.8, 0.0, 2.8, 3.2, 0.2, 2, 5, pan.id + 400);
        if (pan.group == 3 || pan.group == 4) {
          // Timber house sheds bright wooden splinters & planks when ripped apart!
          spawnParticle(pan.x, pan.y, pan.z, v_west * 0.9, 3.2, 0.0, 0.72, 4.4, pan.scorch, 1, 5, pan.id + 900);
        }
      }
    } else if (!pan.grounded) {
      const double tvx = wx * 0.26;
      pan.vx += (tvx - pan.vx) * clampV(dt * 1.35, 0.0, 1.0);
      pan.vy -= kGravity * 0.78 * dt;  // Flat sheet aerodynamic lift slows descent!
      pan.x += pan.vx * dt;
      pan.y += pan.vy * dt;
      pan.z += pan.vz * dt;
      pan.rx += pan.wx * dt;
      pan.ry += pan.wy * dt;
      pan.rz += pan.wz * dt;
      if (pan.y <= 0.35) {
        pan.y = 0.35;
        pan.vy *= -0.18;
        pan.vx *= 0.50;
        pan.vz *= 0.50;
        pan.wx *= 0.45; pan.wy *= 0.45; pan.wz *= 0.45;
        if (std::abs(pan.vy) < 0.45 && std::hypot(pan.vx, pan.vz) < 0.85) {
          pan.grounded = true;
          pan.vy = 0.0;
        }
      }
    }
    if (pan.detached) {
      ++stripped_cnt;
      if (pan.group == 3 || pan.group == 4) ++timber_lost;
    }
  }

  // Steel Industrial Hall #1 heavy portal frame dynamic sway under drag pressure!
  {
    double p_h = 0.0, q_h = 0.0, wx_h = 0.0;
    sampleWaveAtX(28.0, blast_age_s_, p_h, q_h, wx_h);
    const double target_sway = clampV(q_h * 0.0022, -0.06, 0.19) / cfg_.structural_strength;
    hall_frame_sway_vel_ += (28.0 * (target_sway - hall_frame_sway_rad_) - 3.6 * hall_frame_sway_vel_) * dt;
    hall_frame_sway_rad_ = clampV(hall_frame_sway_rad_ + hall_frame_sway_vel_ * dt, -0.08, 0.24);
  }

  // 2. Step 40 Heavy Masonry / Reinforced Concrete Units (8 Chimney Rings, Brick Shop, 20 Apartment Bays)
  int chimney_fallen = 0;
  int apt_collapsed = 0;
  // Check apartment lower-floor collapse cascade (if floor fl fails in section sec, upper floors lose support!)
  bool apt_sec_failed[4][5] = {};
  for (const auto& m : masonry_) {
    if (m.kind == 2 && m.failed && m.section >= 0 && m.section < 4 && m.floor >= 0 && m.floor < 5) {
      apt_sec_failed[m.section][m.floor] = true;
    }
  }

  for (auto& blk : masonry_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(blk.x, blast_age_s_, p_kpa, q_kpa, wx);
    if (!blk.failed) {
      const double refl = (blk.kind == 2 && blk.section == 3) ? 1.85 : 1.35;
      const double p_eff = std::max(0.0, p_kpa) * refl + 0.65 * std::max(0.0, q_kpa);
      blk.damage = std::max(blk.damage, clampV(p_eff / std::max(1.0, blk.fail_p_kpa), 0.0, 1.0));
      bool support_lost = false;
      if (blk.kind == 0 && blk.section >= 2 && chimney_snapped_) support_lost = true;
      if (blk.kind == 2 && blk.floor > 0 && apt_sec_failed[blk.section][blk.floor - 1]) support_lost = true;

      if (p_eff >= blk.fail_p_kpa || support_lost) {
        blk.failed = true;
        if (blk.kind == 0 && blk.section >= 2) chimney_snapped_ = true;
        // Authentic cohesive toppling chimney arc (upper rings swing Westward under gravity instead of popping upward!)
        const double lever = (blk.kind == 0) ? (0.35 + 0.16 * std::max(0, blk.section - 2)) : 0.70;
        blk.vx = clampV(wx * 0.065 * lever - 2.4 * lever, -14.0, -1.6);
        blk.vy = (blk.kind == 0) ? (-0.35 - 0.12 * std::max(0, blk.section - 2)) : 0.2;
        blk.vz = (blk.kind == 0 ? 0.45 : 1.5) * hashDet(blk.id * 23 + 3);
        blk.wx = (blk.kind == 0 ? 0.18 : 0.8) * hashDet(blk.id * 19 + 5);
        blk.wy = (blk.kind == 0 ? 0.25 : 0.9) * hashDet(blk.id * 29 + 7);
        blk.wz = (blk.kind == 0 ? (0.85 + 0.12 * blk.section) : 0.95);
        // Massive brick/concrete pulverization dust cloud!
        spawnParticle(blk.x, blk.y, blk.z, blk.vx * 0.65, 2.4, 0.0, 3.4, 4.4, 0.1, 2, 10, blk.id + 1200);
      }
    } else if (!blk.grounded) {
      blk.vy -= kGravity * dt;
      blk.x += blk.vx * dt;
      blk.y += blk.vy * dt;
      blk.z += blk.vz * dt;
      blk.rx += blk.wx * dt;
      blk.ry += blk.wy * dt;
      blk.rz += blk.wz * dt;
      const double floor_y = std::max(0.55, blk.hy * 0.65);
      if (blk.y <= floor_y) {
        blk.y = floor_y;
        blk.vy *= -0.14;
        blk.vx *= 0.42;
        blk.vz *= 0.42;
        blk.wx *= 0.35; blk.wy *= 0.35; blk.wz *= 0.35;
        if (std::abs(blk.vy) < 0.35 && std::hypot(blk.vx, blk.vz) < 0.6) {
          blk.grounded = true;
          blk.vy = 0.0;
          spawnParticle(blk.x, floor_y + 0.5, blk.z, -2.5, 2.6, 0.0, 2.5, 3.4, 0.1, 2, 5, blk.id + 1800);
        }
      }
    }
    if (blk.failed) {
      if (blk.kind == 0) ++chimney_fallen;
      if (blk.kind == 2) ++apt_collapsed;
    }
  }

  // 3. Step 55 Architectural Windows (Sequential East->West Glass Blowout + Sparkling Glass Shard Clouds!)
  int win_broken = 0;
  for (auto& w : windows_) {
    if (!w.shattered) {
      double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
      sampleWaveAtX(w.x, blast_age_s_, p_kpa, q_kpa, wx);
      const double refl = (w.normal_x > 0.5) ? 2.15 : 1.05;
      if (std::abs(p_kpa) * refl >= w.fail_p_kpa) {
        w.shattered = true;
        const double dir_x = (p_kpa >= 0.0) ? -1.0 : +1.0;  // Positive pushes West; suction pulls East!
        const double v_gl = clampV(std::abs(wx) * 0.20 + 6.5, 6.0, 28.0) * dir_x;
        // Blast sparkling tempered glass shards outward/downwind!
        spawnParticle(w.x, w.y, w.z + (w.normal_x == 0.0 ? 0.35 : 0.0), v_gl, 1.8,
                      (w.normal_x == 0.0 ? 2.8 : 0.0), 0.34, 3.4, 0.0, 3, 5, w.id + 2400);
      }
    }
    if (w.shattered) ++win_broken;
  }

  // 4. Step 2 Steel Chemical Silos (East-face inward shell buckling + Westward lean!)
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

  // 5. Step HV Power Lattice Pylon & 8 German Boulevard Streetlamps
  for (std::size_t pi = 0; pi < poles_.size(); ++pi) {
    auto& pl = poles_[pi];
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(pl.x, blast_age_s_, p_kpa, q_kpa, wx);
    const double target_b = clampV((q_kpa / (pl.kind == 0 ? 46.0 : 28.0)) / cfg_.structural_strength, 0.0, pl.kind == 0 ? 0.62 : 0.78);
    if (target_b > pl.bend_rad) {
      pl.bend_rad += (target_b - pl.bend_rad) * clampV(dt * 5.2, 0.0, 1.0);
    }
    if (pl.kind == 0 && !pl.sparked && p_kpa > 14.0) {
      pl.sparked = true;
      spawnParticle(pl.x, 16.5, pl.z, -8.0, 3.5, 0.0, 1.2, 1.6, 0.0, 5, 16, 3100);
    }
  }

  // 6. Step 16 Genuine DriveSim High+ CC0 GLB Trees (bend, limb shear, snap, bark/splinters/branches/leaves!)
  int trees_snapped = 0;
  for (auto& tr : trees_) {
    double p_kpa = 0.0, q_kpa = 0.0, wx = 0.0;
    sampleWaveAtX(tr.x, blast_age_s_, p_kpa, q_kpa, wx);
    const double u_abs = std::abs(wx);
    const double u_west = -wx;  // Positive when wind pushes West (-X), negative in Eastward suction!
    tr.cur_wind_ms = u_west;
    if (thermal_flash > 0.25 && tr.x > -20.0) {
      const double prox = clampV((tr.x + 25.0) / 75.0, 0.15, 1.0);
      tr.scorch = std::min(0.85, tr.scorch + thermal_flash * prox * 0.55 * dt);
    }

    // Progressive canopy defoliation & Bark_branches shearing
    if (u_abs > 28.0 && tr.leaf_keep > 0.08) {
      const double old_l = tr.leaf_keep;
      const double rate = clampV((u_abs - 28.0) / 68.0 * 1.45, 0.0, 3.4);
      tr.leaf_keep = std::max(0.08, tr.leaf_keep - rate * dt);
      if ((old_l - tr.leaf_keep) > 0.004) {
        const int nl = std::max(2, std::min(8, static_cast<int>((old_l - tr.leaf_keep) * 260.0)));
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
        // Dramatic snap burst: dark bark slabs + pale wood splinters + torn branches + leaves!
        spawnParticle(tr.x, snap_y, tr.z, wx * 0.25 - 4.0, 3.8, 0.0, 0.65, 4.8, tr.scorch, 1, 14, tr.id + 5000);
        spawnParticle(tr.x, snap_y, tr.z, wx * 0.28 - 4.0, 3.2, 0.0, 0.68, 5.0, tr.scorch, 4, 10, tr.id + 6000);
        spawnTreeBranch(tr, wx, 2);
        spawnParticle(tr.x - 1.0, tr.height_m * 0.65, tr.z, wx * 0.32, 3.0, 0.0, 0.36, 4.2, tr.scorch, 0, 14, tr.id + 7000);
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

  // 7. Step 6-DOF Torn Forked Tree Branches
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

  // 8. Step 3D Debris Particles (leaves, splinters, dust, glass shards, dark bark slabs, sparks)
  int n_leaves = 0, n_spl = 0, n_bark = 0, n_glass = 0;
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
      // Sunlit fluttering leaf sprig (sweeps West -> sucks back East in negative phase!)
      p.vx += (wx * 0.38 - p.vx) * clampV(dt * 2.6, 0.0, 1.0);
      p.vy += (-2.0 + 1.6 * std::sin(sim_time_s_ * 7.2 + p.rx)) * dt;
      p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
      p.rx += p.wx * dt; p.ry += p.wy * dt; p.rz += p.wz * dt;
      if (p.y < 0.08) { p.y = 0.08; p.vx *= 0.65; p.vz *= 0.65; p.vy = 0.0; }
      ++n_leaves;
    } else if (p.kind == 1 || p.kind == 3 || p.kind == 4) {
      // Wood splinter (1), glass shard (3), or dark ripped bark shard (4)
      const double dk = (p.kind == 4) ? 1.5 : ((p.kind == 3) ? 1.2 : 0.75);
      p.vx += (wx * 0.25 - p.vx) * clampV(dt * dk, 0.0, 1.0);
      p.vy -= kGravity * (p.kind == 4 ? 0.78 : 0.95) * dt;
      p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
      p.rx += p.wx * dt; p.ry += p.wy * dt; p.rz += p.wz * dt;
      if (p.y < 0.10) { p.y = 0.10; p.vy *= -0.20; p.vx *= 0.55; p.vz *= 0.55; }
      if (p.kind == 1) ++n_spl;
      else if (p.kind == 3) ++n_glass;
      else ++n_bark;
    } else {
      // Dust/masonry cloud (2) or electrical arc spark (5)
      p.vx += (wx * 0.18 - p.vx) * clampV(dt * 0.85, 0.0, 1.0);
      p.vy += (p.kind == 5 ? -4.5 : 1.55) * dt;
      p.x += p.vx * dt; p.y = std::max(0.15, p.y + p.vy * dt); p.z += p.vz * dt;
      if (p.kind == 2) p.scale += 1.25 * dt;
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
  summary_.chimney_rings_fallen = chimney_fallen;
  summary_.windows_total = static_cast<int>(windows_.size());
  summary_.windows_shattered = win_broken;
  summary_.apt_bays_collapsed = apt_collapsed;
  summary_.timber_panels_lost = timber_lost;
  summary_.trees_total = static_cast<int>(trees_.size());
  summary_.trees_snapped = trees_snapped;
  summary_.torn_branches = static_cast<int>(branches_.size());
  summary_.bark_shards = n_bark;
  summary_.wood_splinters = n_spl;
  summary_.glass_shards = n_glass;
  summary_.airborne_leaves = n_leaves;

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
    summary_.status_label = "POST-BLAST DEBRIS & COLLAPSE SETTLING";
  }

  return summary_;
}

std::string UrbanBlastWave3DSolver::statusJson() const {
  char buf[760];
  std::snprintf(
      buf, sizeof(buf),
      "{\"preset\":\"%s\",\"t\":%.3f,\"fx\":%.1f,\"mach\":%.2f,\"pe\":%.1f,\"pw\":%.1f,"
      "\"uw\":%.1f,\"ue\":%.1f,\"ptot\":%d,\"pstr\":%d,\"chim\":%d,\"wtot\":%d,\"wbrk\":%d,"
      "\"aptc\":%d,\"timb\":%d,\"ttot\":%d,\"tsnap\":%d,\"brn\":%d,\"bark\":%d,\"spl\":%d,"
      "\"gls\":%d,\"lvs\":%d,\"ph\":%d,\"st\":\"%s\"}",
      urbanBlastPresetLabel(cfg_.preset), summary_.blast_age_s, summary_.wavefront_x_m,
      summary_.wavefront_mach, summary_.east_peak_p_kpa, summary_.west_peak_p_kpa,
      summary_.peak_wind_west_ms, summary_.peak_suction_east_ms,
      summary_.panels_total, summary_.panels_stripped, summary_.chimney_rings_fallen,
      summary_.windows_total, summary_.windows_shattered, summary_.apt_bays_collapsed,
      summary_.timber_panels_lost, summary_.trees_total, summary_.trees_snapped,
      summary_.torn_branches, summary_.bark_shards, summary_.wood_splinters,
      summary_.glass_shards, summary_.airborne_leaves,
      summary_.blast_phase, summary_.status_label.c_str());
  return buf;
}

}  // namespace ms

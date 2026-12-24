// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 3: Universal 500-Ton Hydraulic Press & Crash Chamber
// Supports Prince Rupert Tempered Glass Explosion, Paper Ream, Brick, 52100 Bearing,
// Rubber, Timber, CFRP Tube, Al Honeycomb, and Yoshimura Thin-Shell Can Buckling!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class PressSpecimenType : std::uint8_t {
  TemperedGlassRupert = 0,   // ~120 MPa compressive skin -> violent supersonic shatter into 96 shards!
  PaperReamStack = 1,        // Layered cellulose compaction & explosive side delamination
  BrickMasonryStack = 2,     // Mohr-Coulomb double-cone shear crushing
  BearingSteel52100 = 3,     // Ultra-hard Hertzian loading -> explosive martensite split
  RubberElastomerBlock = 4,  // Ogden incompressible barreling & edge tear
  TimberOakBlock = 5,        // Orthotropic cellular wall crushing & splitting
  CfrpCompositeTube = 6,     // Progressive frond-splaying delamination energy absorber
  AlHoneycombCore = 7,       // Constant-plateau plastic cell folding
  YoshimuraThinCan = 8,      // Classic diamond shell buckling pattern
};

struct PressFragment3D {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double rx = 0.0;
  double ry = 0.0;
  double rz = 0.0;
  double size = 0.03;
  double temp_c = 25.0;
  bool active = false;
};

struct HydraulicPress500tConfig {
  PressSpecimenType specimen = PressSpecimenType::TemperedGlassRupert;
  double max_force_tonnes = 500.0;  // up to 500 t (~4903 kN)
  double ram_speed_mm_s = 18.0;     // hydraulic ram speed
  bool drop_hammer_mode = false;    // switch from quasi-static press to high-speed drop hammer
};

struct HydraulicPress500tSummary {
  double sim_time_s = 0.0;
  double ram_stroke_mm = 0.0;
  double compression_01 = 0.0;
  double force_kn = 0.0;
  double force_tonnes = 0.0;
  double stress_mpa = 0.0;
  double radial_bulge_ratio = 1.0;
  double peak_temp_c = 25.0;
  double absorbed_energy_kj = 0.0;
  int active_shards = 0;
  double modal_freq_hz = 1850.0;
  double fracture_impulse = 0.0;
  bool shattered_or_crushed = false;
  std::string specimen_name = "Tempered Glass (Prince Rupert)";
  std::string status = "RAM APPROACHING";
};

class HydraulicPressCrash3DSolver {
 public:
  explicit HydraulicPressCrash3DSolver(const HydraulicPress500tConfig& cfg = {});

  void configure(const HydraulicPress500tConfig& cfg);
  void reset();
  HydraulicPress500tSummary step(double dt_s);

  [[nodiscard]] const HydraulicPress500tConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const HydraulicPress500tSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<PressFragment3D>& fragments() const noexcept { return fragments_; }
  [[nodiscard]] std::string statusJson() const;

  /// Classical Koiter / Timoshenko critical elastic buckling stress [MPa] of a thin cylinder.
  [[nodiscard]] static double analyticalCylinderBucklingMpa(
      double youngs_gpa, double poisson, double wall_mm, double radius_mm) noexcept;

 private:
  void loadSpecimenProps();
  void spawnExplosionShards(int count, double radial_speed);

  HydraulicPress500tConfig cfg_{};
  HydraulicPress500tSummary summary_{};
  std::vector<PressFragment3D> fragments_;
  double youngs_gpa_ = 72.0;
  double crit_stress_mpa_ = 380.0;
  double area_mm2_ = 6400.0;
  double density_kg_m3_ = 2500.0;
  double cp_j_kgk_ = 840.0;
  double crit_strain_ = 0.08;
  bool brittle_explosion_ = true;
  double time_s_ = 0.0;
  bool exploded_ = false;
};

[[nodiscard]] PressSpecimenType parsePressSpecimenType(std::string_view name) noexcept;

}  // namespace ms

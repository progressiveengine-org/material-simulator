// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 107 (Tab #63): 3D Granular Media (Drucker-Prager Dry Sand, Military Sandbags,
// Wet Cohesive Clay & Crushed Granite Gravel) -- Cratering, Angle-of-Repose Avalanche
// & Ballistic / Blast Energy Dissipation!
//
// Governing Physics:
//   - Live 44x44 (1,936-node) 3D Drucker-Prager granular heightfield with volume-conserving
//     impact crater excavation, raised ejecta rim & iterative Mohr-Coulomb / Drucker-Prager
//     angle-of-repose relaxation (|grad h| <= tan(phi) + cohesion_slope)!
//   - 32 individual deformable burlap sandbags (4x4x2 staggered fortification wall) absorbing
//     ballistic & blast impulse via inter-granular friction & dilatancy, bursting open on
//     direct hits to pour out 160 ballistic granular sand/gravel/clay ejecta chunks!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class GranScenarioKind : std::uint8_t {
  DrySandCrater = 0,     // Dry silica sand (phi = 33 deg, c = 0 kPa): classic crater + rim + 33 deg avalanche!
  SandbagWallArrest = 1, // 32 stacked burlap sandbags absorbing high-velocity impact & blast (>85% KE damped!)
  WetCohesiveClay = 2,   // Saturated cohesive clay (phi = 18 deg, c = 28 kPa): steep >62 deg uncollapsed pit & clods!
  GravelBallastBerm = 3, // Angular crushed granite gravel (phi = 42 deg, high dilatancy): shallow wide rimmed crater!
};

struct GranConfig {
  GranScenarioKind scenario = GranScenarioKind::DrySandCrater;
  double impact_speed_ms = 620.0;    // Impactor / fragment speed [150 .. 1200 m/s]
  double impactor_mass_kg = 2.5;     // Impactor / shell mass [0.5 .. 15.0 kg]
  double friction_angle_deg = 33.0;  // Internal friction angle phi [15 .. 46 deg]
  double cohesion_kpa = 0.0;         // Cohesive shear strength c [0 .. 45 kPa]
};

struct GranGrain3D {
  double x = 0.0, y = 0.5, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double radius_m = 0.024;
  bool active = false;
  bool landed = false;
};

struct GranSandbag3D {
  double x = 0.0, y = 0.2, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sx = 0.34, sy = 0.16, sz = 0.46;
  double indent = 0.0;  // Local plastic flattening [0..0.45]
  bool ruptured = false;
  bool displaced = false;
};

struct GranMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct GranSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Dry Silica Sand Bed";
  std::string outcome = "GRANULAR TEST BED ARMED";

  double friction_angle_deg = 33.0;
  double cohesion_kpa = 0.0;
  double impact_ke_kj = 0.0;
  double ke_dissipated_pct = 0.0;

  double crater_depth_m = 0.0;
  double crater_diameter_m = 0.0;
  double rim_height_m = 0.0;
  double max_wall_slope_deg = 0.0;
  double penetration_depth_m = 0.0;
  int avalanche_steps = 0;
  int sandbags_ruptured = 0;
  int sandbags_total = 0;
  int ejecta_airborne = 0;
  int ejecta_landed = 0;
  bool impacted = false;
  bool witness_protected = true;
};

[[nodiscard]] GranScenarioKind parseGranScenarioKind(std::string_view name) noexcept;

class GranularSandbags3DSolver {
 public:
  static constexpr int kGridN = 44;             // 44x44 = 1,936 Drucker-Prager granular terrain nodes!
  static constexpr double kBedSpanM = 4.4;      // 4.4 m x 4.4 m granular test pit
  static constexpr double kBaseHeightM = 0.92;  // Resting granular bed surface height

  explicit GranularSandbags3DSolver(const GranConfig& cfg = {});

  void configure(const GranConfig& cfg);
  void reset();
  void launch();
  [[nodiscard]] GranSummary step(double dt_s);

  // Live 3D granular bed mesh (crater bowl + raised rim + avalanche slopes + cohesive/dry color shading!)
  [[nodiscard]] GranMeshData buildGranularBedMesh() const;

  [[nodiscard]] const GranConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const GranSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<GranGrain3D>& grains() const noexcept { return grains_; }
  [[nodiscard]] const std::vector<GranSandbag3D>& sandbags() const noexcept { return bags_; }
  [[nodiscard]] double impactorX() const noexcept { return imp_x_; }
  [[nodiscard]] double impactorY() const noexcept { return imp_y_; }
  [[nodiscard]] double impactorZ() const noexcept { return imp_z_; }
  [[nodiscard]] bool impactorVisible() const noexcept { return imp_active_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  double nextRand() noexcept;
  void buildSandbagFortification();
  void excavateCraterAndEjecta();
  void relaxDruckerPragerAvalanche(int passes);

  GranConfig cfg_{};
  GranSummary summary_{};

  std::vector<double> h_;      // Live granular surface height [kGridN * kGridN]
  std::vector<double> h0_;     // Initial resting surface height (for rim/depth differential)
  std::vector<double> strain_; // Shear deformation intensity for granular shading

  std::vector<GranGrain3D> grains_;
  std::vector<GranSandbag3D> bags_;

  bool launched_ = false;
  bool imp_active_ = false;
  double time_s_ = 0.0;
  double imp_x_ = 0.0, imp_y_ = 2.6, imp_z_ = 0.0;
  double imp_vx_ = 0.0, imp_vy_ = 0.0, imp_vz_ = 0.0;
  std::uint32_t rng_ = 0x53414E44u;
};

}  // namespace ms

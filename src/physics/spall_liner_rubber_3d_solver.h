// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 104 (Tab #60): 3D Ballistic Rubber & Composite Spall Liner --
// Two-Way Coupled 40x40 Hyperelastic Viscoelastic Membrane (Mooney-Rivlin + Kelvin-Voigt)
// Catching 80 Individual 3D Armor Spall Fragments to Protect Armored Crew Compartment!
//
// Governing Physics:
//   - Behind-armor spall cone generation from RHA/AR500 perforation OR non-perforating HESH/Hopkinson scabbing
//   - Live 40x40 (1,600-node) dynamic membrane PDE:
//       rho*h * d2u/dt2 = T_0*(1 + k_MR*|grad u|^2) * laplacian(u) - c_visc * du/dt + mu_kv * laplacian(du/dt) + F_frag
//   - Individual two-way fragment-to-membrane coupling for 80 3D tumbling steel spall fragments:
//       * Sub-V50 fragments stretch local rubber "tenting pockets", lose KE to viscoelastic hysteresis,
//         rebound slightly with the rubber wave, and physically EMBED inside the rubber liner!
//       * Over-V50 fragments tear real open holes in the membrane mesh (torn_cell mask) and continue
//         at Recht-Ipson residual speed with a narrowed exit cone toward the 3-member crew silhouettes!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SpallLinerMaterial : std::uint8_t {
  NoneBareSteel = 0,     // Bare RHA/AR500 steel interior -- wide lethal 64 deg spall cone hits crew!
  BallisticRubber = 1,   // Thick EPDM / Neoprene ballistic rubber (high stretch 280%, huge viscoelastic pockets!)
  RubberKevlar = 2,      // Rubber-matrix + Kevlar 29 aramid composite spall liner (real MBT interior liner!)
  UhmwpeDyneema = 3,     // Ultra-High-Molecular-Weight Polyethylene (Dyneema) high-modulus spall liner
};

enum class SpallThreatScenario : std::uint8_t {
  ApfsdsPerforation = 0, // 120mm APFSDS rod perforation: hot core + 80 high-velocity behind-armor steel fragments
  HeshHopkinsonScab = 1, // 120mm HESH / Sub-V50 impact: armor UNPERFORATED, massive rear Hopkinson scab + 65 fragments!
  HeatJetSpall = 2,      // 105mm HEAT jet exit: narrow glowing copper jet + wide 68 deg hot steel spall spray
};

struct SpallLinerConfig {
  SpallLinerMaterial liner = SpallLinerMaterial::BallisticRubber;
  SpallThreatScenario threat = SpallThreatScenario::ApfsdsPerforation;
  double liner_thickness_mm = 35.0;  // Spall liner thickness [10 .. 60 mm]
  double impact_severity = 1.0;      // Threat energy multiplier [0.6 .. 1.5]
  double liner_gap_mm = 30.0;        // Standoff mounting gap behind RHA back face [10 .. 80 mm]
  bool cutaway_mode = false;         // Optional half-cutaway (z <= 0) for side-profile pocket inspection
};

struct SpallLinerFragment3D {
  double x = 0.0, y = 1.65, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double mass_g = 8.0;
  double radius_m = 0.018;
  double initial_speed_ms = 800.0;
  double current_speed_ms = 800.0;
  double launch_angle_deg = 15.0;
  bool active = false;
  bool is_main_core = false;   // Central penetrating rod/jet core (punches through center of liner)
  bool caught_in_liner = false;// Physically embedded & oscillating inside the stretched rubber pocket!
  bool passed_liner = false;   // Perforated through torn liner cell into crew compartment
  bool hit_crew = false;       // Struck one of the 3 crew mannequin zones
  int crew_zone_hit = -1;      // 0=Driver (left), 1=Gunner (center), 2=Commander (right)
  int catch_ix = 0;            // Membrane grid node where caught fragment is embedded
  int catch_iy = 0;
  double catch_local_y = 0.0;
  double catch_local_z = 0.0;
};

struct SpallLinerMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct SpallLinerSummary {
  double sim_time_s = 0.0;
  std::string liner_name = "Ballistic Rubber (EPDM)";
  std::string threat_name = "APFSDS Perforation";
  std::string outcome = "SPALL LINER TEST RIG ARMED";

  double liner_thickness_mm = 35.0;
  double liner_gap_mm = 30.0;
  int total_fragments = 80;
  int fragments_caught = 0;
  int fragments_penetrated = 0;
  int fragments_in_flight = 0;
  double catch_rate_pct = 0.0;

  double bare_cone_half_deg = 32.0;    // Original behind-armor spall cone half-angle (deg)
  double liner_cone_half_deg = 14.0;   // Narrowed exit cone half-angle after spall liner (deg)
  double max_membrane_bulge_mm = 0.0;  // Live peak rubber tenting deflection (mm)
  double peak_stretch_pct = 0.0;       // Peak engineering tensile strain (%)
  double ke_absorbed_kj = 0.0;         // Total fragment kinetic energy absorbed by viscoelastic rubber (kJ)
  double total_spall_ke_kj = 0.0;      // Total behind-armor spall kinetic energy (kJ)
  int torn_cells = 0;

  // 3 Crew Compartment Mannequin Zones (Driver z=-0.45, Gunner z=0.0, Commander z=+0.45 at x=+1.45 m)
  int crew_hits[3] = {0, 0, 0};
  double crew_survival_pct = 100.0;
  bool impacted = false;
  bool cutaway_mode = false;
};

[[nodiscard]] SpallLinerMaterial parseSpallLinerMaterial(std::string_view name) noexcept;
[[nodiscard]] SpallThreatScenario parseSpallThreatScenario(std::string_view name) noexcept;

class SpallLinerRubber3DSolver {
 public:
  static constexpr int kGridN = 40;              // 40x40 = 1,600 dynamic Mooney-Rivlin membrane nodes!
  static constexpr double kPlateCenterY = 1.65;
  static constexpr double kPlateSpanM = 1.36;    // 1.36 m x 1.36 m interior hull bulkhead + spall liner
  static constexpr double kArmorBackX = 0.0;     // Inner face of steel armor bulkhead
  static constexpr double kCrewWallX = 1.48;     // Crew mannequin & witness plane inside armored bay

  explicit SpallLinerRubber3DSolver(const SpallLinerConfig& cfg = {});

  void configure(const SpallLinerConfig& cfg);
  void setCutawayMode(bool enabled) noexcept { cfg_.cutaway_mode = enabled; }
  void reset();
  void fire();
  [[nodiscard]] SpallLinerSummary step(double dt_s);

  // Live 3D meshes: dynamic 40x40 hyperelastic membrane (with torn holes & rubber pocket color map!)
  // and deformed rear steel bulkhead with spall crater / through-bore!
  [[nodiscard]] SpallLinerMeshData buildRubberLinerMesh() const;
  [[nodiscard]] SpallLinerMeshData buildArmorBulkheadMesh() const;

  [[nodiscard]] const SpallLinerConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SpallLinerSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<SpallLinerFragment3D>& fragments() const noexcept { return frags_; }
  [[nodiscard]] double linerRestX() const noexcept { return kArmorBackX + 0.04 + cfg_.liner_gap_mm * 1e-3 * 1.4; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string coneJson() const;

 private:
  struct LinerProps {
    double areal_density_kgm2 = 42.0;  // Surface mass density rho * h
    double wave_speed_vis = 3.0;       // Scaled transverse membrane wave speed (CFL-safe!)
    double nl_stiffness = 14.0;        // Mooney-Rivlin nonlinear stiffening coefficient
    double visc_damping = 4.2;         // Viscoelastic Kelvin-Voigt hysteresis damping
    double lap_damping = 0.015;        // Spatial shear viscosity
    double v50_ref_ms = 680.0;         // Reference fragment V50 ballistic limit at 35 mm thickness
    double tear_strain = 1.85;         // Membrane tearing threshold deflection gradient
    double cone_narrow_factor = 0.45;  // Exit cone narrowing multiplier for penetrating fragments
  };

  [[nodiscard]] LinerProps linerProps() const noexcept;
  double nextRand() noexcept;
  void spawnSpallCloud();
  void stepMembraneSubstep(double sub_dt);

  SpallLinerConfig cfg_{};
  SpallLinerSummary summary_{};
  std::vector<SpallLinerFragment3D> frags_;

  // 40x40 dynamic hyperelastic membrane state (deflection u_x along +X, velocity v_x, peak strain, torn mask)
  std::vector<double> u_;
  std::vector<double> v_;
  std::vector<double> peak_u_;
  std::vector<double> strain_;
  std::vector<std::uint8_t> torn_;  // (kGridN - 1) x (kGridN - 1) cells

  bool launched_ = false;
  double time_s_ = 0.0;
  std::uint32_t rng_ = 0xB411157Cu;
};

}  // namespace ms

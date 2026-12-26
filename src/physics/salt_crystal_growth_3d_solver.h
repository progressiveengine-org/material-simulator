// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 113 (Tab #69): 3D Salt Crystal Growth, Supersaturation Nucleation,
// Wulff Faceted Habit, Hopper Terraces, Ostwald Ripening & Dendritic Brine Lab
//
// Governing Physics:
//   1. Real Aqueous Solubility Curves C_sat(T) [g solute / 100 g H2O]:
//        - NaCl (Halite, cubic m3m, Hopper stepped cubes): 35.9 + 0.036*(T - 20)
//        - CuSO4*5H2O (Chalcanthite, sapphire triclinic prisms): 20.7 -> 75.4 (20..100 C)
//        - KAl(SO4)2*12H2O (Potassium Alum, diamond-clear octahedra): 5.9 -> 109.0 (20..90 C)
//        - NH4Cl (Ammonium Chloride, rapid dendritic branching): 37.2 -> 77.3 (20..100 C)
//   2. Classical Nucleation Theory (CNT) + Metastable Zone Width (MSZW):
//        sigma = (C - C_sat(T)) / C_sat(T),   r* = 2*gamma_sl*V_m / (R*T*ln(1 + sigma))
//        J(sigma) = A * exp(-B / ln^2(1 + sigma))
//   3. Burton-Cabrera-Frank (BCF) Screw-Dislocation Facet Growth + Mullins-Sekerka Dendrites:
//        v_n(sigma) = k_g * (sigma^2 / sigma_1) * tanh(sigma_1 / sigma)
//   4. Gibbs-Thomson Ostwald Ripening:
//        C_eq(r) = C_sat(T) * exp(r_cap / r)  -> small micro-seeds dissolve to feed dominant gem!
//   5. 3D Solute Diffusion & Rising Depletion Convection Plume (Fick's Law + Solutal Buoyancy)
//      with strict solute mass conservation (m_dissolved + m_crystal == m_initial)!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SaltSpeciesKind : std::uint8_t {
  NaClHalite = 0,       // Cubic {100} NaCl halite & stepped skeletal Hopper cubes (evaporation driven!)
  CuSO4Sapphire = 1,    // Deep sapphire-blue triclinic CuSO4*5H2O prisms (steep cooling solubility!)
  AlumOctahedron = 2,   // Water-clear diamond-like KAl(SO4)2*12H2O {111} octahedra!
  NH4ClDendrite = 3,    // High-supersaturation 3D branching fractal NH4Cl salt dendrites!
};

struct SaltCrystalConfig {
  SaltSpeciesKind species = SaltSpeciesKind::CuSO4Sapphire;
  double start_temp_c = 68.0;       // Initial hot saturated brine temperature [25 .. 92 C]
  double target_temp_c = 20.0;      // Final room cooling temperature [5 .. 55 C]
  double cooling_rate_c_hr = 4.5;   // Cooling rate [0.2 .. 25 C/hr] (slow = large single gem; fast = many seeds!)
  double evap_rate_pct_hr = 0.85;   // Meniscus evaporation rate [0.0 .. 4.0 %/hr]
  double initial_conc_mult = 1.04;  // Initial concentration relative to C_sat(T_start) [0.85 .. 1.45]
  double timelapse_hrs_per_s = 3.5; // Simulation acceleration [0.5 .. 12.0 hours per real second]
  bool seed_on_string = true;       // Hang primary single-crystal seed on nylon string in center of beaker
  bool show_ion_plume = true;       // Render rising solute-depletion Schlieren convection ion plume
};

struct SaltCrystalUnit3D {
  int id = 0;
  float x = 0.0f, y = 0.0f, z = 0.0f;       // Center in beaker world coords (m)
  float rx = 0.0f, ry = 0.0f, rz = 0.0f;    // Crystallographic orientation (rad)
  float radius_m = 0.008f;                  // Current equivalent half-span (m)
  float mass_g = 0.02f;                     // Exact crystallized solid salt mass (g)
  float hopper_depth = 0.0f;                // [0..1] terraced hollow-face Hopper index (high at rapid NaCl growth!)
  float gem_clarity = 1.0f;                 // [0..1] optical gem perfection (drops if grown too fast -> inclusions!)
  bool is_primary_seed = false;
  bool is_dendrite_arm = false;
  bool active = true;
};

struct BrineIonParticle3D {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float depletion = 0.0f;  // 0 = concentrated bulk brine, 1 = light rising depletion Schlieren plume
  float age_s = 0.0f;
};

struct SaltGrowthSummary {
  double sim_hours = 0.0;
  std::string species_name = "CuSO4*5H2O Chalcanthite (Sapphire Triclinic Prism)";
  std::string growth_regime = "BCF SPIRAL FACETED GEM GROWTH";
  std::string outcome = "PRISTINE FACETED SALT CRYSTAL GROWING IN SUPERSATURATED BRINE";

  double temp_c = 68.0;
  double water_mass_g = 250.0;
  double water_level_pct = 100.0;
  double concentration_g_100g = 46.0;
  double solubility_g_100g = 45.0;
  double supersaturation_sigma = 0.0;      // (C - C_sat) / C_sat
  double critical_radius_nm = 1.5;         // CNT critical nucleus radius r* (nm)
  double primary_crystal_mm = 6.0;         // Primary crystal size (mm)
  double total_crystal_mass_g = 0.0;
  double mass_conservation_err_pct = 0.0;  // Strict solute conservation audit!
  double gem_clarity_pct = 96.0;
  int active_crystals = 1;
  int nucleated_total = 0;
  int ostwald_dissolved = 0;
  int dendrite_branches = 0;
};

struct SaltTrajectoryPoint {
  double temp_c = 20.0;
  double conc_g_100g = 35.0;
  double sat_g_100g = 35.0;
  double crystal_g = 0.0;
};

// Reusable exact aqueous crystallization physical primitives
[[nodiscard]] double saltSolubilityGPer100g(SaltSpeciesKind species, double temp_c) noexcept;
[[nodiscard]] double saltDensityGPerCm3(SaltSpeciesKind species) noexcept;
[[nodiscard]] double bcfGrowthVelocityUmPerHr(double sigma, double k_g = 950.0, double sigma_1 = 0.14) noexcept;
[[nodiscard]] SaltSpeciesKind parseSaltSpeciesKind(std::string_view name) noexcept;

class SaltCrystalGrowth3DSolver {
 public:
  static constexpr double kBeakerRadiusM = 0.44;
  static constexpr double kBeakerHeightM = 0.96;
  static constexpr double kInitWaterTopY = 0.78;
  static constexpr int kIonCount = 720;

  explicit SaltCrystalGrowth3DSolver(const SaltCrystalConfig& cfg = {});

  void reset(const SaltCrystalConfig& cfg);
  void updateLiveControls(const SaltCrystalConfig& cfg);
  void dropFreshSeed();
  [[nodiscard]] SaltGrowthSummary step(double dt_real_s);

  [[nodiscard]] const SaltCrystalConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SaltGrowthSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<SaltCrystalUnit3D>& crystals() const noexcept { return crystals_; }
  [[nodiscard]] const std::vector<BrineIonParticle3D>& ions() const noexcept { return ions_; }
  [[nodiscard]] const std::vector<SaltTrajectoryPoint>& trajectory() const noexcept { return trajectory_; }
  [[nodiscard]] double currentWaterTopY() const noexcept { return water_top_y_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string phaseDiagramJson() const;

 private:
  void spawnSecondaryNucleus(bool at_meniscus);
  void spawnDendriteBranch(SaltCrystalUnit3D parent);
  void stepIonPlume(double dt_real_s);
  void updateSummary();

  SaltCrystalConfig cfg_{};
  SaltGrowthSummary summary_{};
  std::vector<SaltCrystalUnit3D> crystals_;
  std::vector<BrineIonParticle3D> ions_;
  std::vector<SaltTrajectoryPoint> trajectory_;

  double sim_hours_ = 0.0;
  double temp_c_ = 68.0;
  double init_water_g_ = 250.0;
  double water_g_ = 250.0;
  double init_total_salt_g_ = 120.0;
  double dissolved_salt_g_ = 120.0;
  double water_top_y_ = kInitWaterTopY;
  double nuc_accum_ = 0.0;
  int next_id_ = 1;
  int nucleated_total_ = 0;
  int ostwald_dissolved_ = 0;
  int dendrite_branches_ = 0;
  std::uint32_t rng_ = 0xC4157A11u;
};

}  // namespace ms

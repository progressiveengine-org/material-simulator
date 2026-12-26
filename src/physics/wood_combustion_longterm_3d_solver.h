// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 116 (Tab #72): Long-Term 3D Wood Combustion Multiphysics
// (Moisture Boiling Plateau -> 3-Component Arrhenius Pyrolysis -> Alligator Char Cracking ->
//  Long-Duration Glowing Charcoal Smoldering -> Ash Blanketing & Mid-Span Log Collapse)
//
// Governing Physics:
//   1. Radial 1D+Axial Multi-Shell Heat & Mass Conservation inside Cylindrical Wood Log (N_r = 12 radial shells):
//        - Bound/free water evaporation at 100 C (latent heat L_v = 2260 kJ/kg) -> steam venting jets!
//        - 3-component Arrhenius pyrolysis (Hemicellulose 240 C, Cellulose 340 C, Lignin 380-520 C)
//          releasing combustible volatile gas (flaming phase) and forming porous charcoal skeleton.
//   2. Heterogeneous Surface Char Oxidation (C + O2 -> CO2/CO, long-term smoldering ember phase):
//        - Diffusion-kinetics limited by ambient O2 airflow / bellows velocity v_air (m/s)
//        - Residual mineral ash layer (1..2.5% dry mass) grows on surface, insulating embers underneath!
//   3. Anisotropic Char Shrinkage & Alligator-Skin Thermal Cracking:
//        - Tangential vs radial char shrinkage opens incandescent glowing fissures exposing red-hot core.
//   4. Mechanical Bending Failure & Log Break-In-Two:
//        - When residual unburned + char section modulus drops below log self-weight across fire grate,
//          the glowing log bows and snaps into two falling halves with a burst of crackling embers!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "physics/air_fluid_3d_solver.h"

namespace ms {

enum class WoodSpeciesKind : std::uint8_t {
  SeasonedOak = 0,     // Dense hardwood (720 kg/m3, 12% MC, high lignin -> 2+ hr hot glowing ember bed!)
  DryPine = 1,         // Light resinous softwood (480 kg/m3, 8% MC -> vigorous tall flame, crackling sparks, fast burnout)
  GreenWetBirch = 2,   // Freshly felled wet birch (640 kg/m3, 48% MC -> long 100 C boiling steam plateau & white smoke!)
  OakForgeEmbers = 3,  // Mature oak charcoal + forced bellows air (3.5 m/s -> 1100 C incandescent white-orange coals!)
};

struct WoodBurningConfig {
  WoodSpeciesKind species = WoodSpeciesKind::SeasonedOak;
  double moisture_pct = 12.0;          // Wood moisture content dry-basis [4 .. 65 %]
  double log_diameter_cm = 14.0;       // Initial log diameter [8 .. 24 cm]
  double airflow_ms = 0.65;            // Ambient draft / forge bellows airspeed [0.10 .. 4.0 m/s]
  double ambient_o2_pct = 20.9;        // Oxygen concentration [10 .. 28 %]
  double timelapse_min_per_s = 3.5;    // Time acceleration [0.5 .. 18.0 burn minutes per real second]
  bool show_cutaway_zones = false;     // Expose concentric radial thermal/moisture/pyrolysis/char cross-section!
};

struct WoodRadialShell {
  double r_frac = 0.5;          // Normalized radius [0 = core .. 1 = bark]
  double temp_c = 22.0;         // Local temperature (C)
  double water_frac = 0.12;     // Remaining water mass fraction relative to dry wood
  double wood_frac = 1.0;       // Remaining virgin wood (hemicellulose + cellulose + lignin) [0..1]
  double char_frac = 0.0;       // Porous charcoal mass fraction [0..0.38]
  double ash_frac = 0.0;        // Residual mineral ash mass fraction [0..0.025]
};

struct WoodAxialRing3D {
  float x = 0.0f;               // Axial center position along log [-0.62 .. +0.62 m]
  float y = 0.24f;              // Vertical center (sags & drops when log snaps!)
  float z = 0.0f;
  float rz = 0.0f;              // Bending tilt angle (rad)
  float radius_m = 0.075f;      // Current outer radius (shrinks as char burns away!)
  float surface_temp_c = 22.0f;
  float core_temp_c = 22.0f;
  float char_cover = 0.0f;      // [0..1] surface black char coverage
  float crack_glow = 0.0f;      // [0..1] glowing alligator-skin fissure intensity
  float ash_cover = 0.0f;       // [0..1] powdery white mineral ash blanket
  float burn_factor = 1.0f;     // Central fire-pit exposure weight [0.45 at ends .. 1.0 at center]
};

struct WoodFireParticle3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float life = 0.0f;
  float max_life = 1.0f;
  float intensity = 1.0f;
  float light_shade = 0.85f;  // Exact 3D Beer-Lambert directional sunlight transmittance from embedded Navier-Stokes CFD!
  float fire_scatter = 0.0f;  // Warm orange internal firelight scatter inside smoke belly!
};

struct WoodBurningHistoryPt {
  double time_min = 0.0;
  double wood_pct = 100.0;
  double char_pct = 0.0;
  double surface_c = 22.0;
  double core_c = 22.0;
  double hrr_kw = 0.0;
};

struct WoodMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct WoodBurningSummary {
  double burn_minutes = 0.0;
  std::string species_name = "Seasoned White Oak (720 kg/m3, 12% MC)";
  std::string burn_phase = "IGNITION & MOISTURE DRYING";
  std::string outcome = "LOG SURFACE HEATING -- BOUND MOISTURE EVAPORATING";

  double surface_temp_c = 22.0;
  double core_temp_c = 22.0;
  double flame_height_cm = 0.0;
  double heat_release_kw = 0.0;
  double radiant_ember_kw = 0.0;
  double remaining_mass_pct = 100.0;
  double moisture_remaining_pct = 100.0;
  double virgin_wood_pct = 100.0;
  double charcoal_pct = 0.0;
  double ash_mass_g = 0.0;
  double char_depth_mm = 0.0;
  double log_diameter_now_cm = 14.0;
  double crack_index_pct = 0.0;
  double snap_time_min = -1.0;
  bool log_snapped = false;
  bool flaming_active = false;
  bool smoldering_embers = false;
};

// Reusable exact wood thermochemistry primitives
[[nodiscard]] double woodDryDensityKgM3(WoodSpeciesKind species) noexcept;
[[nodiscard]] double woodCharYieldFrac(WoodSpeciesKind species) noexcept;
[[nodiscard]] double woodAshFraction(WoodSpeciesKind species) noexcept;
[[nodiscard]] double arrheniusRatePerMin(double pre_exp, double ea_kj_mol, double temp_c) noexcept;
[[nodiscard]] WoodSpeciesKind parseWoodSpeciesKind(std::string_view name) noexcept;

class WoodCombustionLongterm3DSolver {
 public:
  static constexpr int kRadialShells = 12;
  static constexpr int kAxialRings = 44;
  static constexpr double kLogLengthM = 1.24;
  static constexpr int kFlameCount = 460;
  static constexpr int kSmokeCount = 720;
  static constexpr int kSparkCount = 220;

  explicit WoodCombustionLongterm3DSolver(const WoodBurningConfig& cfg = {});

  void reset(const WoodBurningConfig& cfg);
  void updateLiveControls(const WoodBurningConfig& cfg);
  void blowBellowsGust();
  void pokeAndCrackLog();
  [[nodiscard]] WoodBurningSummary step(double dt_real_s);

  [[nodiscard]] const WoodBurningConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const WoodBurningSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::array<WoodRadialShell, kRadialShells>& radialShells() const noexcept { return shells_; }
  [[nodiscard]] const std::array<WoodAxialRing3D, kAxialRings>& axialRings() const noexcept { return rings_; }
  [[nodiscard]] const std::vector<WoodFireParticle3D>& flames() const noexcept { return flames_; }
  [[nodiscard]] const std::vector<WoodFireParticle3D>& smoke() const noexcept { return smoke_; }
  [[nodiscard]] const std::vector<WoodFireParticle3D>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const std::vector<WoodBurningHistoryPt>& history() const noexcept { return history_; }
  [[nodiscard]] double ashMoundHeightM() const noexcept { return ash_mound_h_; }
  [[nodiscard]] double emberBedGlow() const noexcept { return ember_bed_glow_; }
  [[nodiscard]] const AirFluid3DSolver& airCfd() const noexcept { return air_cfd_; }
  [[nodiscard]] WoodMeshData buildBurningLogMesh() const;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string historyJson() const;

 private:
  void spawnSparkBurst(int count, float ox, float oy, float oz);
  void stepParticles(double dt_real_s);
  void updateSummary();

  WoodBurningConfig cfg_{};
  WoodBurningSummary summary_{};
  std::array<WoodRadialShell, kRadialShells> shells_{};
  std::array<WoodAxialRing3D, kAxialRings> rings_{};
  std::vector<WoodFireParticle3D> flames_;
  std::vector<WoodFireParticle3D> smoke_;
  std::vector<WoodFireParticle3D> sparks_;
  std::vector<WoodBurningHistoryPt> history_;
  AirFluid3DSolver air_cfd_;

  double burn_min_ = 0.0;
  double init_dry_mass_g_ = 10000.0;
  double init_water_mass_g_ = 1200.0;
  double volatile_flux_gs_ = 0.0;
  double char_burn_gs_ = 0.0;
  double steam_flux_gs_ = 0.0;
  double bellows_boost_ms_ = 0.0;
  double ash_mound_h_ = 0.025;
  double ember_bed_glow_ = 0.25;
  double snap_progress_ = 0.0;
  double snap_time_min_ = -1.0;
  bool log_snapped_ = false;
  std::uint32_t rng_ = 0xB017F17Eu;
};

}  // namespace ms

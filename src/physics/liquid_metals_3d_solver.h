// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 119 (Tab #75): 3D Liquid Metals & Hand-Melting Alloys Lab
//   (Mercury Hg, Gallium Ga, Golden Cesium Cs & Field's Metal Bi-In-Sn)
//
// Governing Multiphysics:
//   1. Enthalpy-Method Stefan Melting & Solidification (Hand Heat 36.6 C vs Room 20 C vs Hot Tea 75 C):
//        - Exact latent heat of fusion plateau L_f (Ga: 29.76 C / 80.1 kJ/kg, Cs: 28.44 C, Field's: 62.0 C, Hg: -38.83 C)
//        - Solid faceted metallic crystal melts smoothly into spreading mirror-chrome liquid-metal pools & droplets!
//   2. High-Surface-Tension Non-Wetting Droplet Dynamics (Mercury gamma = 486 mN/m, theta = 140 deg):
//        - Bond-number flattening Bo = rho * g * R^2 / gamma (tiny beads = crisp spheres, large puddles = convex pillows!)
//        - Impact shattering into elastic mirror beads + volume-conserving coalescence with Rayleigh-Lamb ripples
//        - Archimedes steel-nut buoyancy on dense liquid mercury (rho_Fe = 7870 vs rho_Hg = 13534 -> 58.2% submergence!)
//   3. Gallium-Induced Liquid Metal Embrittlement (LME) of Aluminum 6061-T6:
//        - Grain-boundary diffusion front penetrates Al beam -> intergranular strength drops >90%
//        - Solid aluminum snaps like dry biscuit under gentle finger pressure (~18 N) into crystalline crumbs!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class LiquidMetalScenario : std::uint8_t {
  GalliumHandMelt = 0,       // Solid Gallium crystal ingot (29.76 C) melting on a 36.6 C warm hand plate into mirror pool!
  MercuryShatterFloat = 1,   // Mercury (486 mN/m, 140 deg) shattering into mirror beads, coalescing & floating a steel nut!
  GalliumAluminumLME = 2,    // Liquid Gallium diffusing into Al 6061-T6 grain boundaries -> snaps like cracker under finger!
  FourMetalMeltRace = 3,     // Side-by-side melt race: Hg (-38.8 C) | Golden Cs (28.5 C) | Ga (29.76 C) | Field's (62 C)!
  OxideFilmTrail = 4,        // Native Ga2O3 oxide skin leaves persistent metallic smear film on warm palm vs clean bare Hg & HCl wash!
};

enum class LiquidMetalTint : std::uint8_t {
  MercuryChrome = 0,   // Pure ultra-reflective silver-chrome Hg (13,534 kg/m3)
  GalliumBlue = 1,     // Cool bluish-silver crystalline/liquid Ga (5,910 kg/m3, Tm = 29.76 C)
  CesiumGold = 2,      // Pale lustrous golden liquid metal Cs (1,930 kg/m3, Tm = 28.44 C)
  FieldsPlatinum = 3,  // Warm pewter-platinum eutectic Bi-In-Sn (7,880 kg/m3, Tm = 62.0 C)
};

struct LiquidMetalsConfig {
  LiquidMetalScenario scenario = LiquidMetalScenario::GalliumHandMelt;
  double plate_temp_c = 36.6;      // Heated hand / hotplate temperature (10..85 C; 36.6 C = human palm!)
  double impact_energy = 1.0;      // Drop impact / finger tap impulse multiplier
  double surface_tension_mul = 1.0;// Surface tension scaling (for testing high-gamma bead cohesion)
  double finger_load_n = 18.0;     // Applied finger bend load on Al beam in LME scenario (N)
  bool coalesce_enabled = true;    // Allow liquid metal droplets to merge back together upon contact
  bool oxide_skin_enabled = true;  // True = Air (21% O2) forms sticky Ga2O3 oxide film on palm; False = HCl bath strips oxide!
};

struct LiquidMetalBlob3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float radius = 0.05f;
  float flatten_y = 0.85f;         // Bond-number vertical flattening (1.0 = sphere, 0.35 = flat convex pillow)
  float liquid_frac = 1.0f;        // 0 = faceted solid crystal ingot, 1 = smooth mirror liquid droplet!
  float temp_c = 22.0f;
  float osc_amp = 0.0f;            // Rayleigh-Lamb capillary oscillation amplitude after impact/coalescence
  float osc_phase = 0.0f;
  LiquidMetalTint tint = LiquidMetalTint::GalliumBlue;
  bool active = false;
  bool is_ingot_core = false;      // Blends chamfered crystal-ingot SDF when liquid_frac < 1!
};

struct MetalRaceSpecimen {
  std::string symbol;
  std::string name;
  double melt_temp_c = 29.76;
  double density_kgm3 = 5910.0;
  double gamma_nm = 0.718;
  double latent_kjkg = 80.1;
  double cp_jkgk = 371.0;
  double temp_c = 20.0;
  double enthalpy_jkg = 0.0;
  double liquid_frac = 0.0;
  double center_x = 0.0;
  LiquidMetalTint tint = LiquidMetalTint::GalliumBlue;
};

struct AlCrumb3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float rx = 0, ry = 0, rz = 0;
  float size = 0.015f;
  bool active = false;
};

struct LiquidMetalsSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Gallium (Ga, Tm = 29.76 C) Melting on 36.6 C Warm Palm Plate";
  std::string phase_regime = "ISOTHERMAL STEFAN MELTING PLATEAU (29.76 C)";
  std::string outcome = "SOLID CRYSTALLINE GALLIUM MELTING FROM HAND HEAT INTO MIRROR LIQUID METAL!";

  double plate_temp_c = 36.6;
  double metal_temp_c = 29.76;
  double liquid_fraction_pct = 0.0;
  double contact_angle_deg = 128.0;
  double surface_tension_mnm = 718.0;
  double bond_number = 0.0;
  double total_mass_g = 0.0;
  double mass_error_pct = 0.0;
  int active_droplets = 0;
  int coalesce_events = 0;

  // Mercury buoyancy metrics
  double bolt_y_m = 0.08;
  double bolt_submerged_pct = 0.0;
  bool bolt_floating = false;

  // Gallium + Aluminum LME metrics
  double lme_diffusion_mm = 0.0;
  double al_strength_mpa = 276.0;
  double al_strength_pct = 100.0;
  bool al_beam_fractured = false;
  int al_crumb_count = 0;

  // 4-Metal Race count
  int melted_metal_count = 1;

  // Native Ga2O3 oxide skin & persistent palm smear film metrics (Scenario 4: OxideFilmTrail)
  double oxide_film_nm = 0.0;        // Peak deposited Ga2O3 + micro-Ga metallic stain thickness on palm skin (nm)
  double stained_area_cm2 = 0.0;     // Palm skin area coated by persistent silvery-grey oxide smear (cm2)
  double receding_angle_deg = 128.0; // Low ~38 deg sticky pinned Ga2O3 in air vs ~152 deg oxide-free Ga in HCl!
  double oxide_yield_nm = 0.0;       // Cabrera-Mott Ga2O3 surface yield stress (0.50 N/m in air vs 0.00 N/m in HCl)
  double hg_trail_nm = 0.0;          // Reference bare Mercury trail on same palm (always 0.0 nm -- non-wetting!)
};

[[nodiscard]] LiquidMetalScenario parseLiquidMetalScenario(std::string_view name) noexcept;

class LiquidMetals3DSolver {
 public:
  static constexpr int kMaxBlobs = 48;
  static constexpr int kMaxCrumbs = 28;
  static constexpr int kFilmN = 128;
  static constexpr double kDishRadius = 0.42;
  static constexpr double kFilmMinX = -0.22;
  static constexpr double kFilmMaxX = +0.26;
  static constexpr double kFilmMinZ = -0.18;
  static constexpr double kFilmMaxZ = +0.20;

  explicit LiquidMetals3DSolver(const LiquidMetalsConfig& cfg = {});

  void reset(const LiquidMetalsConfig& cfg);
  void updateLiveControls(const LiquidMetalsConfig& cfg);
  void triggerImpactOrPress();

  [[nodiscard]] LiquidMetalsSummary step(double dt_s);

  [[nodiscard]] const LiquidMetalsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const LiquidMetalsSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<LiquidMetalBlob3D>& blobs() const noexcept { return blobs_; }
  [[nodiscard]] const std::vector<MetalRaceSpecimen>& specimens() const noexcept { return specimens_; }
  [[nodiscard]] const std::vector<AlCrumb3D>& crumbs() const noexcept { return crumbs_; }
  [[nodiscard]] const std::vector<std::uint8_t>& filmRgba() const noexcept { return film_rgba_; }
  [[nodiscard]] double palmSurfaceY(double x, double z) const noexcept;
  [[nodiscard]] double boltPosY() const noexcept { return bolt_y_; }
  [[nodiscard]] double boltTiltRad() const noexcept { return bolt_tilt_; }
  [[nodiscard]] double lmeBeamBendM() const noexcept { return lme_bend_m_; }
  [[nodiscard]] double lmeFracSplitM() const noexcept { return lme_split_m_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  void initGalliumHandMelt();
  void initMercuryShatterFloat();
  void initGalliumAluminumLME();
  void initFourMetalRace();
  void initOxideFilmTrail();

  void stepStefanEnthalpy(MetalRaceSpecimen& sp, double dt, double heat_coeff);
  void stepGalliumHandMelt(double dt);
  void stepMercuryDynamics(double dt);
  void stepGalliumLME(double dt);
  void stepFourMetalRace(double dt);
  void stepOxideFilmTrail(double dt);
  void depositFilmStamp(double wx, double wz, double rad, double intensity);
  void updateSummary();

  LiquidMetalsConfig cfg_{};
  LiquidMetalsSummary summary_{};
  std::vector<LiquidMetalBlob3D> blobs_;
  std::vector<MetalRaceSpecimen> specimens_;
  std::vector<AlCrumb3D> crumbs_;
  std::vector<float> film_thick_;   // kFilmN * kFilmN persistent Ga2O3 oxide film thickness (0..1 -> 0..32 nm)
  std::vector<float> film_crease_;  // kFilmN * kFilmN stubborn dermal-crease trapped grey oxide stain (0..1)
  std::vector<float> film_fresh_;   // kFilmN * kFilmN freshly sheared mirror-silver metallic streak (0..1)
  std::vector<std::uint8_t> film_rgba_;
  double smear_boost_ = 0.0;

  double sim_time_s_ = 0.0;
  double init_vol_m3_ = 0.0;
  int coalesce_count_ = 0;

  // Steel nut floating on dense liquid Mercury
  double bolt_y_ = 0.24;
  double bolt_vy_ = 0.0;
  double bolt_tilt_ = 0.0;
  double bolt_submerged_ = 0.0;
  bool bolt_impacted_ = false;

  // Aluminum 6061-T6 beam under Gallium LME
  double lme_pen_mm_ = 0.0;
  double lme_strength_mpa_ = 276.0;
  double lme_bend_m_ = 0.0;
  double lme_split_m_ = 0.0;
  bool lme_fractured_ = false;

  std::uint32_t rng_ = 0x47A11109u;
};

}  // namespace ms

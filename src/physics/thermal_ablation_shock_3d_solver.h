// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 106 (Tab #62): 3D Thermodynamics, Thermal Protection Materials (TPS Ablation /
// Pyrolysis / Aerogel / Steel Laser Burn-Through) & Brittle Thermal Shock Fracture!
//
// Governing Physics:
//   - Live 3D transient Fourier heat conduction on a 24x24x10 (5,760-voxel) thermal slab:
//       rho*cp * dT/dt = div(k * grad(T)) + Q_flux - epsilon*sigma_SB*(T^4 - T_amb^4) - Q_abl
//   - Endothermic pyrolysis & Stefan moving-boundary ablation recession (mm) with real 3D crater
//     recession and open burn-through holes when recession >= thickness!
//   - Hasselman thermal shock fracture criterion:
//       sigma_th = E * alpha_CTE * deltaT / (1 - nu) > sigma_f  -> 3D radial & polygonal crack network!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ThermMaterialKind : std::uint8_t {
  PicaTpsAblator = 0,         // Carbon-phenolic re-entry TPS heat shield: high ablation heat, cool backface!
  SilicaAerogelTile = 1,      // LI-900 / Silica aerogel super-insulator: 1650 K glowing front, 300 K cold back!
  SteelBurnthrough = 2,       // 12 mm structural steel under fiber laser / thermite: rapid conduction & molten burn-through!
  GlassThermalShock = 3,      // Red-hot borosilicate glass / ceramic quenched by cold 285 K water -> instant thermal shock cracks!
};

struct ThermConfig {
  ThermMaterialKind material = ThermMaterialKind::PicaTpsAblator;
  double heat_flux_mw_m2 = 6.5;   // Incident plasma/laser/thermite heat flux [1.0 .. 15.0 MW/m2]
  double thickness_mm = 32.0;     // Thermal slab thickness [8 .. 60 mm]
  double spot_radius_mm = 95.0;   // Thermal jet / quench spot radius [40 .. 180 mm]
  double quench_delta_k = 640.0;  // Initial preheat delta-T for Thermal Shock mode [200 .. 900 K]
  bool cutaway_mode = true;       // z <= 0 thermal cross-section exposing internal temperature gradient!
};

struct ThermParticle3D {
  double x = 0.0, y = 1.50, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 2200.0;
  double radius_m = 0.012;
  bool active = false;
  bool is_quench_drop = false;
};

struct ThermCrackSeg3D {
  float x0 = 0.0f, y0 = 0.0f, z0 = 0.0f;
  float x1 = 0.0f, y1 = 0.0f, z1 = 0.0f;
};

struct ThermMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct ThermHistorySample {
  double time_s = 0.0;
  double front_temp_k = 300.0;
  double back_temp_k = 300.0;
  double recession_mm = 0.0;
};

struct ThermSummary {
  double sim_time_s = 0.0;
  std::string material_name = "PICA Carbon-Phenolic TPS";
  std::string regime_label = "ARMED";
  std::string outcome = "THERMAL TEST CHAMBER ARMED";

  double heat_flux_mw_m2 = 6.5;
  double thickness_mm = 32.0;
  double front_temp_k = 300.0;
  double back_temp_k = 300.0;
  double max_grad_k_mm = 0.0;
  double recession_mm = 0.0;
  double mass_ablated_pct = 0.0;
  double thermal_stress_mpa = 0.0;
  double fracture_strength_mpa = 90.0;
  double hasselman_ratio = 0.0;  // sigma_th / sigma_f (>1.0 => thermal shock fracture!)
  int crack_count = 0;
  bool burned_through = false;
  bool thermal_shock_cracked = false;
  bool cutaway_mode = true;
};

[[nodiscard]] ThermMaterialKind parseThermMaterialKind(std::string_view name) noexcept;

class ThermalAblationShock3DSolver {
 public:
  static constexpr int kNX = 24;
  static constexpr int kNZ = 24;
  static constexpr int kNY = 10;  // 10 through-thickness layers (top y = hot face, bottom y = protected backface!)
  static constexpr double kSlabSpanM = 0.96;
  static constexpr double kSlabBaseY = 1.18;
  static constexpr double kMaxSimS = 14.0;

  explicit ThermalAblationShock3DSolver(const ThermConfig& cfg = {});

  void configure(const ThermConfig& cfg);
  void setCutawayMode(bool enabled) noexcept { cfg_.cutaway_mode = enabled; summary_.cutaway_mode = enabled; }
  void reset();
  void ignite();
  [[nodiscard]] ThermSummary step(double dt_s);

  // Live 3D cutaway slab mesh colored by true blackbody/thermal colormap + 3D ablation crater & burn-through!
  [[nodiscard]] ThermMeshData buildThermalSlabMesh() const;

  [[nodiscard]] const ThermConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const ThermSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<ThermParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const std::vector<ThermCrackSeg3D>& cracks() const noexcept { return cracks_; }
  [[nodiscard]] const std::vector<ThermHistorySample>& history() const noexcept { return history_; }
  [[nodiscard]] double slabVisualThicknessM() const noexcept;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string tempHistoryJson() const;

 private:
  struct MatProps {
    double rho = 270.0;         // kg/m3
    double cp = 1450.0;         // J/(kg*K)
    double k_cond = 0.22;       // W/(m*K)
    double t_ablate_k = 2150.0; // Pyrolysis/ablation or melting onset (K)
    double latent_mj_kg = 18.0; // Effective heat of ablation / fusion (MJ/kg)
    double emissivity = 0.86;
    double young_gpa = 6.0;
    double cte_1e6 = 2.0;       // Thermal expansion coefficient (1e-6 / K)
    double poisson = 0.22;
    double sigma_f_mpa = 85.0;  // Tensile fracture strength for thermal shock
    bool ablative = true;
    bool is_quench = false;
  };

  [[nodiscard]] MatProps matProps() const noexcept;
  double nextRand() noexcept;
  void spawnThermalParticles(int count, bool quench_mode);
  void generateThermalShockCracks();
  static void tempToRgb(double temp_k, bool is_char, float& r, float& g, float& b) noexcept;

  ThermConfig cfg_{};
  ThermSummary summary_{};

  // 3D voxel temperature field T[iy * kNX * kNZ + ix * kNZ + iz] (iy=0 backface, iy=kNY-1 hot top face)
  std::vector<double> temp_;
  // 2D top-surface ablation / melting recession depth [ix * kNZ + iz] in meters
  std::vector<double> recess_;
  std::vector<double> char_frac_;
  std::vector<std::uint8_t> burned_cell_;  // (kNX-1)*(kNZ-1)

  std::vector<ThermParticle3D> particles_;
  std::vector<ThermCrackSeg3D> cracks_;
  std::vector<ThermHistorySample> history_;

  bool active_ = false;
  double time_s_ = 0.0;
  std::uint32_t rng_ = 0x74686572u;
};

}  // namespace ms

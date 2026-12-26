// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 115 (Tab #71): 3D Ferrofluid Rosensweig Magnetohydrodynamic (MHD) Spikes
// & Faraday-Lenz Eddy-Current Magnetic Braking Lab
//
// Governing Physics:
//   1. Cowley-Rosensweig Normal-Field Instability (1967):
//        - Capillary wavenumber k_c = sqrt(rho * g / sigma), hexagonal wavelength lambda_c = 2*pi / k_c
//        - Critical magnetization M_c^2 = (2 / mu_0) * (1 + 1 / chi_0) * sqrt(rho * g * sigma)
//        - Langevin paramagnetic curve M(H) = M_s * (coth(alpha*H) - 1/(alpha*H))
//        - Supercritical hexagonal Rosensweig cone array tilted along 3D magnetic dipole flux lines B(r)!
//   2. Faraday-Lenz Eddy-Current Drag in Conducting Cylindrical Tubes (Acrylic vs Al 6061 vs Copper vs 77K Cryo-Cu):
//        - F_Lenz(v) = (45*pi / 1024) * (mu_0^2 * m^2 * sigma(T) * h_wall / a^4) * v
//        - Terminal velocity v_term = m_mag * g / c_Lenz
//        - Joule dissipation P_Joule = F_Lenz * v -> real eddy-current ring heating delta_T!
//   3. Bloch-Gruneisen / Cryogenic Copper Conductivity Boost:
//        - Cooling pure Cu from 300 K -> 77 K raises sigma_Cu by 7.8x -> ultra-slow magnetic levitation descent!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class FerroLenzScenario : std::uint8_t {
  RosensweigDish = 0,       // Glossy black EFH1 ferrofluid pool over solenoid + orbiting N52 probe magnet!
  LenzTripleTubeDrop = 1,   // Simultaneous N52 drop through Acrylic (free-fall) vs Aluminum vs Pure Copper pipe!
  FerroBoltHedgehog = 2,    // Magnetized vertical steel sculpture bolt climbing with 3D radial ferrofluid spikes!
  CryoCopper77KLenz = 3,    // Liquid-nitrogen 77 K cooled Copper tube (7.8x sigma) -> ultra-slow frozen fall!
};

struct FerroLenzConfig {
  FerroLenzScenario scenario = FerroLenzScenario::RosensweigDish;
  double coil_field_mt = 85.0;       // Solenoid / dipole magnetic flux density B_0 [0 .. 280 mT]
  double surface_tension_mnm = 29.0; // Ferrofluid surface tension sigma [15 .. 72 mN/m]
  double susceptibility = 2.6;       // Initial magnetic susceptibility chi_0 [0.6 .. 6.0]
  double tube_temp_k = 300.0;        // Conducting tube temperature [77 .. 400 K] (77 K = LN2 cryo copper!)
  double magnet_br_t = 1.42;         // N52 Neodymium remanence B_r [0.40 .. 1.48 T]
  bool orbit_probe_magnet = true;    // Orbit secondary N52 dipole magnet over ferrofluid dish
};

struct LenzTubeMagnetState {
  std::string tube_name;
  double sigma_s_m = 0.0;            // Electrical conductivity at tube_temp_k (S/m)
  double y_m = 0.88;                 // Vertical magnet height inside 0.90 m tube (m)
  double vy_ms = 0.0;                // Vertical velocity (m/s, negative downward)
  double lenz_force_n = 0.0;         // Upward magnetic braking force (N)
  double joule_power_w = 0.0;        // Instantaneous eddy-current Joule heating (W)
  double tube_temp_rise_k = 0.0;     // Cumulative local eddy-ring warming (K)
  double drop_time_s = 0.0;          // Measured fall time to bottom (s)
  bool landed = false;
};

struct FerroMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<std::uint32_t> indices;
};

struct FerroLenzSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Ferrofluid Rosensweig MHD Hexagonal Spikes (EFH1)";
  std::string regime_label = "SUPERCRITICAL ROSENSWEIG SPIKE LATTICE";
  std::string outcome = "ROSENSWEIG INSTABILITY ACTIVE -- HEXAGONAL SPIKES LOCKED TO MAGNETIC FLUX!";

  double applied_b_mt = 85.0;
  double critical_bc_mt = 14.5;
  double wavelength_mm = 9.8;
  double peak_spike_mm = 0.0;
  double magnetization_ka_m = 0.0;
  int active_spikes = 0;

  double acrylic_fall_s = 0.0;
  double aluminum_fall_s = 0.0;
  double copper_fall_s = 0.0;
  double copper_vterm_ms = 0.0;
  double peak_lenz_force_n = 0.0;
  double peak_eddy_power_w = 0.0;
  double copper_sigma_ms_m = 59.6;
  bool supercritical = false;
};

// Reusable exact MHD & Faraday-Lenz physical functions
[[nodiscard]] double ferrofluidCriticalFieldMt(double rho_kg_m3, double sigma_n_m, double chi_0) noexcept;
[[nodiscard]] double ferrofluidCriticalWavelengthMm(double rho_kg_m3, double sigma_n_m) noexcept;
[[nodiscard]] double langevinMagnetization(double h_ka_m, double ms_ka_m, double chi_0) noexcept;
[[nodiscard]] double copperConductivityAtTemp(double temp_k) noexcept;
[[nodiscard]] double lenzTubeDragCoeff(double sigma_s_m, double magnet_br_t, double tube_radius_m, double wall_m) noexcept;
[[nodiscard]] FerroLenzScenario parseFerroLenzScenario(std::string_view name) noexcept;

class FerrofluidLenz3DSolver {
 public:
  static constexpr int kGridN = 52;
  static constexpr double kDishRadiusM = 0.42;
  static constexpr double kTubeHeightM = 0.92;
  static constexpr double kMagnetMassKg = 0.042;  // 42 g N52 cylindrical NdFeB slug

  explicit FerrofluidLenz3DSolver(const FerroLenzConfig& cfg = {});

  void reset(const FerroLenzConfig& cfg);
  void updateLiveControls(const FerroLenzConfig& cfg);
  void releaseMagnets();
  void pulseMagneticField();
  [[nodiscard]] FerroLenzSummary step(double dt_s);

  [[nodiscard]] const FerroLenzConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const FerroLenzSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::array<LenzTubeMagnetState, 3>& tubeMagnets() const noexcept { return magnets_; }
  [[nodiscard]] std::array<float, 3> probeMagnetPos() const noexcept { return probe_pos_; }
  [[nodiscard]] double effectiveFieldMt() const noexcept { return eff_b_mt_; }
  [[nodiscard]] FerroMeshData buildFerrofluidSurfaceMesh() const;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string curveJson() const;

 private:
  void updateSummary();

  FerroLenzConfig cfg_{};
  FerroLenzSummary summary_{};
  std::array<LenzTubeMagnetState, 3> magnets_{};
  std::vector<float> height_field_;
  std::vector<float> vel_field_;

  double sim_time_s_ = 0.0;
  double eff_b_mt_ = 85.0;
  double pulse_boost_mt_ = 0.0;
  double peak_spike_mm_ = 0.0;
  int active_spikes_ = 0;
  std::array<float, 3> probe_pos_{0.18f, 0.24f, 0.0f};
};

}  // namespace ms

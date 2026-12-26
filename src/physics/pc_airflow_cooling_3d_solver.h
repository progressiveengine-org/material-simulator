// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 112 (Tab #68): 3D PC Case Airflow & Thermal Cooling CFD Lab
// (True 3D Eulerian Incompressible Navier-Stokes + Boussinesq Thermal Buoyancy +
//  Darcy-Forchheimer Porous Mesh/Heatsink Drag + Fan P-Q Actuator Disks +
//  2-Way Conjugate Heat Transfer for CPU / GPU / VRM / NVMe SSD!)
//
// Governing Physics:
//   1. 3D Navier-Stokes Momentum + Thermal Buoyancy on 28x24x14 ATX Mid-Tower CFD grid (480x460x230 mm):
//        du/dt + (u . grad)u = -(1/rho) grad(p) + nu lap(u) + beta*g*(T - T_amb)*e_y + f_fan - f_porous(u)
//        div(u) = 0  (enforced via SOR Poisson pressure projection around solid motherboard/GPU/PSU obstacles!)
//   2. 3D Convective-Diffusive Air Energy Equation:
//        dT/dt + (u . grad)T = alpha lap(T) + Q_heatsink / (rho * c_p)
//   3. 2-Way Conjugate Heat Transfer (CHT) Thermal Network:
//        C_k * dT_k/dt = TDP_k - h_k(|u_local|) * A_k * (T_k - T_air_local)
//      with real CPU throttling at 95 C, GPU throttling at 84 C, and hot-air recirculation feedback!
//   4. Live 3D Airflow Visualization:
//        - 1,600 advected 3D smoke/stream tracer particles colored by local air temperature (22 C cyan -> 70 C red)
//        - 48 3D velocity streamlines integrated through the live 3D CFD field
//        - Mid-plane 2D continuous thermal slice heatmap inside the ATX case!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class PcCoolingPreset : std::uint8_t {
  BalancedPositiveMesh = 0,   // 3x Front Intake + 1x Rear + 1x Rear-Top Exhaust (+Pa positive pressure, optimal!)
  ChokedGlassFront = 1,       // Solid glass front panel (starved intake, hot GPU recirculation into CPU!)
  NegativeAllExhaust = 2,     // 1x Front + 3x Exhaust (-Pa negative pressure, rear PCIe dust ingestion!)
  TopFrontConflict = 3,       // Top-front exhaust stealing cold intake air before it hits the CPU tower!
  CloggedDustFilter = 4,      // 80% dust-clogged front mesh + 500 W GPU stress (Darcy porous choke!)
};

struct PcAirflowConfig {
  PcCoolingPreset preset = PcCoolingPreset::BalancedPositiveMesh;
  double intake_rpm = 1400.0;        // Front intake fans speed [400 .. 2600 RPM]
  double exhaust_rpm = 1300.0;       // Rear + top exhaust fans speed [400 .. 2600 RPM]
  double cpu_tdp_w = 220.0;          // CPU package heat load [65 .. 320 W]
  double gpu_tdp_w = 420.0;          // Flagship 3-fan GPU heat load [120 .. 550 W]
  double dust_clog_pct = 10.0;       // Front dust filter clogging [0 .. 95 %] (Darcy resistance!)
  double ambient_c = 22.0;           // Room ambient intake temperature [15 .. 38 C]
  bool side_glass_closed = true;     // Tempered glass side panel closed (ducted) vs open test bench
  bool top_front_intake = false;     // Noctua mod: flip top-front fan from exhaust to intake!
  bool show_thermal_slice = true;    // Render translucent mid-plane 3D air temperature slice
};

struct PcFanSpec {
  std::string name;
  float x = 0.0f, y = 0.0f, z = 0.0f;       // Center in world studio coords (m)
  float nx = 1.0f, ny = 0.0f, nz = 0.0f;    // Airflow blowing unit direction
  float radius_m = 0.16f;
  double rpm = 1400.0;
  double angle_rad = 0.0;
  bool is_intake = true;
  bool active = true;
};

struct PcAirTracer3D {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float temp_c = 22.0f;
  float age_s = 0.0f;
  float max_age_s = 2.0f;
};

struct PcThermalSliceMesh {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct PcAirflowSummary {
  double sim_time_s = 0.0;
  std::string preset_name = "Balanced Positive-Pressure Mesh ATX (3 In / 2 Out)";
  std::string pressure_regime = "POSITIVE PRESSURE (+Pa, Dust-Resistant)";
  std::string outcome = "OPTIMAL LAMINAR AIRFLOW -- COOL CPU & GPU TEMPERATURES";

  double cpu_temp_c = 22.0;
  double gpu_temp_c = 22.0;
  double vrm_temp_c = 22.0;
  double nvme_temp_c = 22.0;
  double exhaust_air_c = 22.0;
  double case_static_pressure_pa = 0.0;  // Positive (+Pa) = clean positive pressure, Negative (-Pa) = dust suction!
  double total_intake_cfm = 0.0;
  double total_exhaust_cfm = 0.0;
  double peak_air_speed_ms = 0.0;
  double hot_recirc_pct = 0.0;           // % of case volume trapped in hot stagnant recirculation (>44 C, <0.35 m/s)
  double fan_noise_dba = 26.0;
  bool cpu_throttling = false;
  bool gpu_throttling = false;
};

struct PcTempHistoryPoint {
  double t_s = 0.0;
  double cpu_c = 22.0;
  double gpu_c = 22.0;
  double vrm_c = 22.0;
  double exhaust_c = 22.0;
};

[[nodiscard]] PcCoolingPreset parsePcCoolingPreset(std::string_view name) noexcept;
[[nodiscard]] double estimateFanNoiseDba(double intake_rpm, double exhaust_rpm, int active_fans) noexcept;

class PcAirflowCooling3DSolver {
 public:
  // 3D CFD Eulerian Grid covering ATX Mid-Tower interior (scaled 2.5x in 3D viewport for crystal-clear readability!):
  // World case interior box: x in [-0.60, +0.60] (front=+0.60 -> rear=-0.60, Wait: left=-0.60 rear, right=+0.60 front!)
  // Let's make Front Intake on the RIGHT (+X = +0.60) blowing LEFT (-X) toward Rear Exhaust (-X = -0.60) & Top (+Y = 1.15)!
  // That matches classic left-side tempered glass ATX showcase framing (front on right, IO/rear on left)!
  static constexpr int kNx = 28;
  static constexpr int kNy = 24;
  static constexpr int kNz = 14;
  static constexpr int kTracerCount = 1600;
  static constexpr double kCaseXMin = -0.62;
  static constexpr double kCaseXMax = +0.62;
  static constexpr double kCaseYMin = 0.06;
  static constexpr double kCaseYMax = 1.22;
  static constexpr double kCaseZMin = -0.30;
  static constexpr double kCaseZMax = +0.30;

  explicit PcAirflowCooling3DSolver(const PcAirflowConfig& cfg = {});

  void reset(const PcAirflowConfig& cfg);
  void updateLiveControls(const PcAirflowConfig& cfg);
  [[nodiscard]] PcAirflowSummary step(double dt_s);

  [[nodiscard]] const PcAirflowConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const PcAirflowSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<PcFanSpec>& fans() const noexcept { return fans_; }
  [[nodiscard]] const std::vector<PcAirTracer3D>& tracers() const noexcept { return tracers_; }
  [[nodiscard]] const std::vector<PcTempHistoryPoint>& history() const noexcept { return history_; }

  // Live 3D visualization outputs
  [[nodiscard]] PcThermalSliceMesh buildThermalSliceMesh() const;
  void buildStreamlineSegments(std::vector<float>& out_pos, std::vector<float>& out_col) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string historyJson() const;

 private:
  [[nodiscard]] static inline std::size_t idx3(int i, int j, int k) noexcept {
    return static_cast<std::size_t>((k * kNy + j) * kNx + i);
  }

  void configureFansAndObstacles();
  void sampleFieldTrilinear(
      double wx, double wy, double wz,
      double& out_u, double& out_v, double& out_w, double& out_temp) const noexcept;
  void stepCfdFluid(double dt);
  void stepThermalConjugate(double dt);
  void stepTracers(double dt);
  void respawnTracer(PcAirTracer3D& tr);
  void updateSummary();

  PcAirflowConfig cfg_{};
  PcAirflowSummary summary_{};

  // 3D CFD Eulerian fields (size = kNx * kNy * kNz = 9,408 cells)
  std::vector<float> u_, v_, w_;
  std::vector<float> u_tmp_, v_tmp_, w_tmp_;
  std::vector<float> p_, div_;
  std::vector<float> temp_, temp_tmp_;
  std::vector<std::uint8_t> solid_;    // 1 = solid obstacle (PSU shroud, GPU body, motherboard rear)
  std::vector<float> porous_drag_;     // Darcy porous resistance (front dust filter + CPU/GPU fin stacks!)

  std::vector<PcFanSpec> fans_;
  std::vector<PcAirTracer3D> tracers_;
  std::vector<PcTempHistoryPoint> history_;

  double time_s_ = 0.0;
  double cpu_c_ = 28.0;
  double gpu_c_ = 28.0;
  double vrm_c_ = 26.0;
  double nvme_c_ = 26.0;
  double case_dp_pa_ = 0.0;
  double intake_cfm_ = 0.0;
  double exhaust_cfm_ = 0.0;
  double peak_spd_ms_ = 0.0;
  double exhaust_air_c_ = 22.0;
  double hot_recirc_pct_ = 0.0;
  std::uint32_t rng_ = 0xA1F03D9Bu;
};

}  // namespace ms

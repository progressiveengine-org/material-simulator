// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class MegastructureScenario : std::uint8_t {
  SkyscraperKarmanTmd = 0,   // 450m supertall Karman vortex shedding + 800t pendulum TMD
  ArchDamSeepagePiping = 1,  // 220m concrete arch dam Darcy seepage, Terzaghi piping & flood overtopping
  TunnelTbmRockburst = 2,    // TBM excavation Peck Gaussian settlement trough & deep Hoek-Brown rockburst
  TacomaBridgeFlutter = 3,   // Suspension bridge Theodorsen/Selberg aeroelastic torsional flutter
};

struct MegastructureConfig {
  MegastructureScenario scenario = MegastructureScenario::SkyscraperKarmanTmd;
  double wind_or_head_val = 42.0;   // Wind speed [m/s] or Dam reservoir head [m] or Tunnel depth [m]
  double primary_dim_m = 450.0;     // Tower height [m], Dam height [m], TBM diam [m], Bridge span [m]
  bool mitigation_enabled = true;   // TMD active / Cut-off grout wall / Shotcrete bolts / Deck fairing
  double soil_or_rock_quality = 0.65;// Normalized RMR/void ratio index [0.2 .. 1.0]
};

struct MegastructureNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double dx = 0.0, dy = 0.0, dz = 0.0;
  double stress_or_grad = 0.0;
  bool damaged = false;
};

struct MegastructureSummary {
  double sim_time_s = 0.0;
  double vortex_or_flutter_hz = 0.0;
  double critical_velocity_m_s = 0.0;
  double peak_sway_or_settle_m = 0.0;
  double tmd_accel_milli_g = 0.0;
  double seepage_gradient_i = 0.0;
  double piping_critical_ic = 1.0;
  double rockburst_energy_kj_m3 = 0.0;
  double safety_factor = 2.0;
  bool failure_triggered = false;
  std::string status = "STABLE";
};

[[nodiscard]] MegastructureScenario parseMegastructureScenario(std::string_view name) noexcept;

/// Full-Scale Civil Megastructures & Geomechanics 3D Multiphysics Solver:
/// Covers supertall Karman vortex resonance & TMD, arch dam Darcy seepage & Terzaghi piping,
/// TBM Peck subsidence & deep rockburst, and suspension bridge aeroelastic flutter.
class MegastructuresGeomech3DSolver {
 public:
  explicit MegastructuresGeomech3DSolver(const MegastructureConfig& cfg = {});

  void reset();
  [[nodiscard]] MegastructureSummary step(double dt_s);
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const MegastructureConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<MegastructureNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const MegastructureSummary& summary() const noexcept { return summary_; }

  [[nodiscard]] static double analyticalStrouhalHz(double wind_m_s, double width_m, double st = 0.14) noexcept;
  [[nodiscard]] static double analyticalTerzaghiCriticalGradient(double gs, double void_ratio) noexcept;
  [[nodiscard]] static double analyticalPeckMaxSettlementMm(double vol_loss_pct, double radius_m, double trough_i_m) noexcept;

 private:
  MegastructureConfig cfg_{};
  std::vector<MegastructureNode3D> nodes_;
  double time_s_ = 0.0;
  double sway_x_ = 0.0, sway_v_ = 0.0;
  double tmd_x_ = 0.0, tmd_v_ = 0.0;
  MegastructureSummary summary_{};
};

}  // namespace ms

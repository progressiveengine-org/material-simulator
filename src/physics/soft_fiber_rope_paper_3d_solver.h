// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 6: 3D XPBD Soft Bodies, Kevlar Ballistic Weave,
// 7-Strand Steel Wire Rope Progressive Snap & Whip Recoil, Wet/Dry Paper Tear,
// Ogden Rubber Shear & Side-by-Side 5-Material Contrast Arena!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SoftBodyScenario : std::uint8_t {
  KevlarBallisticWeave = 0,
  SteelWireRopeSnap = 1,
  WetDryPaperTear = 2,
  RubberElastomerShear = 3,
  FiveMaterialContrast = 4,  // Glass vs Rubber vs Paper vs Steel Cable vs Kevlar side-by-side!
};

struct SoftNode3D {
  int group = 0;  // strand/material index
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double strain = 0.0;
  double stress_mpa = 0.0;
  bool pinned = false;
  bool torn = false;
};

struct SoftBodyConfig {
  SoftBodyScenario scenario = SoftBodyScenario::KevlarBallisticWeave;
  double tension_or_impact = 85.0;   // kN for rope/paper/rubber OR m/s*5 for Kevlar impact
  double moisture_pct = 15.0;        // 0..100% paper cellulose hydrogen-bond weakening
  double temp_c = 22.0;
};

struct SoftBodySummary {
  double sim_time_s = 0.0;
  int total_nodes = 0;
  int torn_fibers = 0;
  int intact_strands = 7;
  double peak_stress_mpa = 0.0;
  double max_strain = 0.0;
  double whip_recoil_m_s = 0.0;
  double wave_speed_m_s = 7900.0;
  double energy_absorbed_j = 0.0;
  double modal_freq_hz = 320.0;
  double fracture_impulse = 0.0;
  bool ruptured = false;
  std::string status = "XPBD ELASTIC TENSION";
};

class SoftFiberRopePaper3DSolver {
 public:
  explicit SoftFiberRopePaper3DSolver(const SoftBodyConfig& cfg = {});

  void configure(const SoftBodyConfig& cfg);
  void reset();
  SoftBodySummary step(double dt_s);

  [[nodiscard]] const SoftBodyConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SoftBodySummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<SoftNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] std::string statusJson() const;

  /// Exact 1D longitudinal elastic bar / aramid yarn wave speed c = sqrt(E / rho) [m/s].
  [[nodiscard]] static double analyticalYarnWaveSpeedMs(double youngs_gpa, double density_kg_m3) noexcept;

 private:
  void initGeometry();

  SoftBodyConfig cfg_{};
  SoftBodySummary summary_{};
  std::vector<SoftNode3D> nodes_;
  double time_s_ = 0.0;
};

[[nodiscard]] SoftBodyScenario parseSoftBodyScenario(std::string_view name) noexcept;

}  // namespace ms

// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class PressLayerMaterial : std::uint8_t {
  Steel4340 = 0,
  TemperedGlass = 1,
  RubberNR = 2,
  PineWood = 3,
  ConcreteC30 = 4,
  AlHoneycomb = 5,
  HollowSteelTube = 6,
};

struct PressLayerBlock3D {
  int layer_idx = 0;
  PressLayerMaterial mat = PressLayerMaterial::Steel4340;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sx = 0.16, sy = 0.04, sz = 0.16;
  double stress_mpa = 0.0;
  double strain = 0.0;
  double damage = 0.0;
  bool shattered = false;
};

struct AcousticEmissionBurst {
  double time_ms = 0.0;
  double freq_khz = 120.0;
  double energy_db = 75.0;
  int layer_idx = 0;
};

struct PressV3Config {
  double tonnage_limit_t = 2000.0;
  double platen_speed_mm_s = 28.0;
  double slowmo_scale = 1.0;        // 1.0 = real-time, 0.001 = 10,000 fps fracture replay!
  int punch_profile = 0;            // 0=Flat Platen, 1=Wedge V-Die, 2=Hemispherical Indenter
  int assembly_preset = 0;          // 0=Steel+Glass+Rubber+Wood Stack, 1=Hollow Tube+Concrete+Honeycomb
};

struct PressV3Summary {
  double sim_time_ms = 0.0;
  double platen_y_mm = 220.0;
  double force_tons = 0.0;
  double peak_stress_mpa = 0.0;
  double absorbed_energy_kj = 0.0;
  int shattered_layers = 0;
  int total_layers = 4;
  int acoustic_bursts = 0;
  double peak_ae_db = 0.0;
  double slip_mm = 0.0;
  bool stalled_at_limit = false;
};

/// 2000-Ton Multilayer Hydraulic Press 3.0 Studio:
/// Compresses arbitrary multi-material stacked assemblies with shaped dies (Flat / V-Wedge / Indenter),
/// interfacial slip, 0.001x (10,000 fps) fracture capture, and Acoustic Emission (AE) crack bursts.
class PressMultilayerV3Solver {
 public:
  explicit PressMultilayerV3Solver(const PressV3Config& cfg = {});

  void configure(const PressV3Config& cfg);
  void reset();
  [[nodiscard]] PressV3Summary step(double dt_s);
  [[nodiscard]] std::string acousticLogJson() const;

  [[nodiscard]] const PressV3Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<PressLayerBlock3D>& blocks() const noexcept { return blocks_; }
  [[nodiscard]] const std::vector<AcousticEmissionBurst>& acousticBursts() const noexcept { return bursts_; }
  [[nodiscard]] const PressV3Summary& lastSummary() const noexcept { return summary_; }

 private:
  PressV3Config cfg_;
  double time_s_ = 0.0;
  double platen_y_ = 0.22;
  std::vector<PressLayerBlock3D> blocks_;
  std::vector<AcousticEmissionBurst> bursts_;
  PressV3Summary summary_{};
};

}  // namespace ms

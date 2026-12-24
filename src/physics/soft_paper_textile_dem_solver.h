// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class SoftMatterDemMode : std::uint8_t {
  PaperOrigamiWetting = 0,  // Anisotropic paper: crease memory, capillary water wetting (10x strength drop) & tear
  KevlarBallisticWeave = 1, // Yarn-level 3D Kevlar/UHMWPE weave stopping a 9mm/.357 bullet (warp/weft pullout & snap)
  GranularDem3D = 2,        // 3D Discrete Element Method (DEM): Hertz-Mindlin sand/snow, wet cohesion & retaining wall
};

struct SoftDemParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double r = 0.016;
  double stress_or_wet = 0.0;  // Moisture [0..1] OR yarn tension OR contact force
  bool broken = false;
  int kind = 0;                // 0=paper/yarn/grain, 1=bullet/wall
};

struct SoftMatterDemConfig {
  SoftMatterDemMode mode = SoftMatterDemMode::KevlarBallisticWeave;
  double moisture_or_vel = 365.0;  // Paper water saturation [0..100%] OR bullet vel [m/s] OR sand water [%]
  double tension_or_mu = 0.58;     // Paper pull [N] OR yarn layers [1..32] OR DEM friction mu [0.2..1.0]
};

struct SoftMatterDemSummary {
  double sim_time_s = 0.0;
  // Paper Wetting & Origami
  double wet_tensile_mpa = 0.0;    // Drops ~10x when saturated!
  double crease_angle_deg = 0.0;
  double wetted_area_pct = 0.0;
  // Kevlar Ballistic Weave
  double back_face_deflect_mm = 0.0;
  int snapped_yarns = 0;
  bool bullet_stopped = true;
  // 3D Granular DEM
  int grain_count = 0;
  double angle_of_repose_deg = 32.0;
  double wall_pressure_kpa = 0.0;  // Rankine active earth pressure on retaining wall
};

[[nodiscard]] SoftMatterDemMode parseSoftMatterDemMode(std::string_view name) noexcept;

/// Soft, Fibrous, Paper/Origami Wetting, Yarn-Level Ballistic Kevlar Weave & 3D Granular DEM Solver.
class SoftPaperTextileDemSolver {
 public:
  explicit SoftPaperTextileDemSolver(const SoftMatterDemConfig& cfg = {});

  void configure(const SoftMatterDemConfig& cfg);
  void reset();
  [[nodiscard]] SoftMatterDemSummary step(double dt_s);

  [[nodiscard]] const SoftMatterDemConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<SoftDemParticle3D>& particles() const noexcept { return pts_; }
  [[nodiscard]] const SoftMatterDemSummary& lastSummary() const noexcept { return summary_; }

 private:
  SoftMatterDemConfig cfg_;
  double time_s_ = 0.0;
  std::vector<SoftDemParticle3D> pts_;
  SoftMatterDemSummary summary_{};
};

}  // namespace ms

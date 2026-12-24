// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class ShellRopeCompositeMode : std::uint8_t {
  PaperFoilCrumpleTear = 0,   // Thin shell with permanent plastic hinges, Mode-III tear & thermal charring
  CosseratWireRopeSnap = 1,   // 3D multi-strand Cosserat rod (bending + twist + sequential strand rupture & recoil)
  CfrpHashinDelamination = 2, // 8-ply [0/+45/-45/90]s CFRP laminate: CLT + Hashin 3D + Tsai-Wu + delamination
};

struct ShellNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double plastic_crease = 0.0;  // Accumulated plastic hinge fold [rad]
  double char_fraction = 0.0;   // Thermal scorch / pyrolysis [0..1]
  bool pinned = false;
  bool torn = false;
};

struct RopeNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double twist_rad = 0.0;       // Cosserat Bishop frame twist angle along centerline
  double twist_vel = 0.0;
  double tension_n = 0.0;
  int intact_strands = 6;       // 6 wire/aramid strands progressively snapping!
  bool pinned = false;
  bool snapped = false;
};

struct CompositePlyState {
  int ply_index = 0;
  double angle_deg = 0.0;
  double sigma_1_mpa = 0.0;     // Fiber-direction stress
  double sigma_2_mpa = 0.0;     // Transverse matrix stress
  double tau_12_mpa = 0.0;      // In-plane shear stress
  double hashin_fiber = 0.0;    // >= 1.0 => fiber rupture
  double hashin_matrix = 0.0;   // >= 1.0 => transverse matrix cracking
  double tsai_wu = 0.0;
  double delamination = 0.0;    // >= 1.0 => interlaminar shear separation
};

struct ShellRopeCompositeConfig {
  ShellRopeCompositeMode mode = ShellRopeCompositeMode::PaperFoilCrumpleTear;
  double load_n = 1200.0;        // Pulling / crushing / bending force [N]
  double twist_or_heat = 350.0;  // Applied twist torque (Nm) OR thermal heat flux (K)
  double thickness_mm = 0.8;     // Sheet/laminate thickness [mm]
  int material_variant = 0;      // 0 = Kraft Paper / Steel Wire / T300 CFRP, 1 = Al Foil / Kevlar Rope / E-Glass
};

struct ShellRopeCompositeSummary {
  double sim_time_s = 0.0;
  int node_count = 0;
  int torn_edges = 0;
  double max_crease_deg = 0.0;
  double mean_char_pct = 0.0;
  int intact_strands = 6;
  int broken_strands = 0;
  double rope_peak_tension_kn = 0.0;
  double max_twist_deg = 0.0;
  double max_hashin_fiber = 0.0;
  double max_hashin_matrix = 0.0;
  double max_tsai_wu = 0.0;
  double max_delamination = 0.0;
  int failed_plies = 0;
  bool catastrophic_failure = false;
};

[[nodiscard]] ShellRopeCompositeMode parseShellRopeCompositeMode(std::string_view name) noexcept;

/// Unified 3D Solver for Non-Volumetric & Anisotropic Structures:
///   - Thin Shells / Paper / Sheet Metal (hinged plastic creasing, Mode-III tearing & charring)
///   - Multi-Strand 3D Cosserat Wire / Aramid Ropes (bending + torsion + progressive strand snap & recoil)
///   - Multi-Ply CFRP / GFRP Laminates (Classical Lamination Theory + Hashin 3D + Tsai-Wu + Delamination)
class ShellsRopesCompositesSolver {
 public:
  explicit ShellsRopesCompositesSolver(const ShellRopeCompositeConfig& cfg = {});

  void configure(const ShellRopeCompositeConfig& cfg);
  void reset();
  [[nodiscard]] ShellRopeCompositeSummary step(double dt_s);

  [[nodiscard]] const ShellRopeCompositeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ShellNode3D>& shellNodes() const noexcept { return shell_; }
  [[nodiscard]] int shellNx() const noexcept { return shell_nx_; }
  [[nodiscard]] int shellNy() const noexcept { return shell_ny_; }
  [[nodiscard]] const std::vector<RopeNode3D>& ropeNodes() const noexcept { return rope_; }
  [[nodiscard]] const std::vector<CompositePlyState>& plies() const noexcept { return plies_; }
  [[nodiscard]] const ShellRopeCompositeSummary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluateCfrpLaminate();

  ShellRopeCompositeConfig cfg_;
  double time_s_ = 0.0;
  int shell_nx_ = 10;
  int shell_ny_ = 8;
  std::vector<ShellNode3D> shell_;
  std::vector<std::uint8_t> torn_h_;
  std::vector<RopeNode3D> rope_;
  std::vector<CompositePlyState> plies_;
  ShellRopeCompositeSummary summary_{};
};

}  // namespace ms

#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class OrigamiMetamaterialScenario : int {
  MiuraSolarArray = 0,   // NASA/JAXA rigid-foldable Miura-Ori deployable space solar wing (exact nu_xy < 0!)
  KreslingBistable = 1,  // 3-tier chiral Kresling bistable origami cylinder (double-well U(h) & snap-through!)
  AuxeticBowtie = 2,     // 3D re-entrant inverted-hexagon auxetic lattice in tensile rig (lateral expansion!)
  HoneycombCompare = 3,  // Side-by-side uniaxial tension duel: Auxetic (nu < 0) vs Conventional Honeycomb (nu > 0)!
};

struct OrigamiMetamaterialConfig {
  OrigamiMetamaterialScenario scenario = OrigamiMetamaterialScenario::MiuraSolarArray;
  double deploy_01 = 0.62;         // Deployment / axial actuation fraction (0.06 .. 0.98)
  double sector_angle_deg = 60.0;  // Miura sector angle alpha (48..74 deg) / auxetic re-entrant angle scale
  double crease_stiffness = 1.0;   // Elastic crease/bar stiffness multiplier (0.25 .. 3.0)
  int polygon_sides = 6;           // Kresling N-gon polygon order (6 .. 8)
  bool auto_actuate = true;        // Smooth harmonic actuation cycling through deploy / snap-through / stretch
};

struct OrigamiPanel3D {
  std::array<float, 3> p0{};
  std::array<float, 3> p1{};
  std::array<float, 3> p2{};
  std::array<float, 3> p3{};
  bool is_triangle = false;
  float strain_01 = 0.0f;  // 0 = zero elastic strain (cool sapphire/gold), 1 = peak barrier strain (crimson/amber)
  int material_kind = 0;   // 0=Solar PV Blue, 1=Gold Kapton/Kresling, 2=Auxetic Cyan, 3=Honeycomb Gold
};

struct OrigamiStrut3D {
  std::array<float, 3> a{};
  std::array<float, 3> b{};
  float radius = 0.022f;
  float strain_01 = 0.0f;
  int material_kind = 0;   // 0=Titanium Hinge, 1=Auxetic Cobalt Strut, 2=Honeycomb Amber Strut, 3=Steel Rig Frame
};

struct OrigamiMetamaterialSummary {
  double sim_time = 0.0;
  double effective_deploy = 0.62;    // Active instantaneous deploy/actuation value (0..1)
  double poisson_ratio = -0.50;      // Instantaneous Poisson's ratio nu (< 0 for Miura & Auxetic!)
  double poisson_ref_conv = 1.03;    // Reference conventional hexagonal honeycomb Poisson's ratio (> 0)
  double axial_strain_pct = 0.0;     // Applied axial strain eps_y (%)
  double lateral_strain_pct = 0.0;   // Resulting transverse lateral strain eps_x (%)
  double area_ratio = 1.0;           // Deployed-to-stowed footprint expansion factor (Miura-Ori)
  double strain_energy_mj = 0.0;     // Total elastic bar/hinge strain energy (mJ)
  double axial_force_n = 0.0;        // Actuation axial force F = dU/dh (negative in Kresling snap-through!)
  double twist_angle_deg = 0.0;      // Chiral twist angle of Kresling cylinder top platen (deg)
  double max_rigid_err = 0.0;        // Max rigid-panel edge/angle invariance error (Miura-Ori)
  int panel_count = 0;
  int strut_count = 0;
  bool in_negative_stiffness = false;
  bool all_finite = true;
};

/// Exact analytical Miura-Ori in-plane Poisson's ratio nu_xy = -cos^2(alpha) / (cos^2(phi) - cos^2(alpha)) < 0.
[[nodiscard]] double evalMiuraPoissonRatio(double alpha_deg, double deploy_01);

/// Exact Kresling elastic double-well potential U(h) [J] & equilibrium twist phi*(h) [rad] for one chiral tier.
[[nodiscard]] double evalKreslingTierEnergy(
    double h, int sides, double radius, double h0, double phi0_rad, double k_bar, double& out_phi_rad);

/// Exact Gibson-Ashby cellular lattice Poisson's ratio nu_yx = sin(theta)*(H/L + sin(theta)) / cos^2(theta).
[[nodiscard]] double evalCellularPoissonRatio(double h_over_l, double theta_deg);

[[nodiscard]] OrigamiMetamaterialScenario parseOrigamiScenario(const std::string& name);
[[nodiscard]] std::string origamiScenarioName(OrigamiMetamaterialScenario s);

/// Scene 138 (Tab #94): Pure C++26 Rigid-Foldable Miura-Ori Space Solar Array, Kresling Bistable
/// Twisting Origami Cylinder & Negative-Poisson-Ratio (nu < 0) Auxetic Mechanical Metamaterial Lab!
class OrigamiAuxetic3DSolver {
 public:
  explicit OrigamiAuxetic3DSolver(const OrigamiMetamaterialConfig& cfg = {});

  void reset(const OrigamiMetamaterialConfig& cfg);
  void updateLiveControls(const OrigamiMetamaterialConfig& cfg);
  void triggerSnapPulse();
  void step(double dt_frame);

  [[nodiscard]] const OrigamiMetamaterialConfig& config() const { return cfg_; }
  [[nodiscard]] const OrigamiMetamaterialSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<OrigamiPanel3D>& panels() const { return panels_; }
  [[nodiscard]] const std::vector<OrigamiStrut3D>& struts() const { return struts_; }
  [[nodiscard]] double crossheadY() const { return crosshead_y_; }
  [[nodiscard]] double baseY() const { return base_y_; }
  [[nodiscard]] double refHalfWidth() const { return ref_half_width_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string mechanicsPlotJson() const;

 private:
  void rebuildGeometry();
  void buildMiuraSolarArray(double deploy_u);
  void buildKreslingCylinder(double deploy_u);
  void buildAuxeticRig(double deploy_u, bool compare_honeycomb);

  OrigamiMetamaterialConfig cfg_{};
  OrigamiMetamaterialSummary summary_{};
  std::vector<OrigamiPanel3D> panels_;
  std::vector<OrigamiStrut3D> struts_;
  double crosshead_y_ = 1.0;
  double base_y_ = -1.0;
  double ref_half_width_ = 1.0;
  double snap_pulse_phase_ = 0.0;
};

}  // namespace ms

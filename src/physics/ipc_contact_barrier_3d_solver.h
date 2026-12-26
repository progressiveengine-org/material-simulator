// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 110 (Tab #66): IPC Interpenetration-Free Barrier Contact & Coulomb Stick-Slip Friction Engine
// (Incremental Potential Contact, Li et al. SIGGRAPH 2020 + Conservative Advancement CCD +
//  C^1 Mollified Stribeck Coulomb Friction — Progressive Engine 0.4.0 Contact Core Candidate!)
//
// Governing Physics:
//   1. Exact C^2 IPC Logarithmic Barrier Potential (unsigned gap d in (0, d_hat)):
//        b(d, d_hat)   = -(d - d_hat)^2 * ln(d / d_hat)
//        b'(d, d_hat)  = -2*(d - d_hat)*ln(d / d_hat) - (d - d_hat)^2 / d   (< 0, repulsive!)
//        b''(d, d_hat) = -2*ln(d / d_hat) - 3*(d - d_hat)/d + (d - d_hat)^2 / d^2  (> 0, SPD!)
//   2. Conservative Advancement + Bisection Continuous Collision Detection (CCD):
//      Computes maximal collision-free step alpha_ccd in (0, 1] before EVERY substep commit
//      so unsigned separation d_min > 0 strictly — zero tunneling even at 1000:1 mass ratios
//      and self-folding thin metal accordion sheets!
//   3. C^1 Mollified Coulomb Stick-Slip Friction with Stribeck Weakening:
//        f_1(x) = -x^2 / eps_v^2 + 2*x / eps_v  (x < eps_v: STICK)  |  1 (x >= eps_v: SLIP)
//        mu(v_t) = mu_k + (mu_s - mu_k) * exp(-v_t / v_c)
//   4. Live A/B Comparison Mode: `IpcBarrierCcd` (strict zero penetration) vs `NaivePenalty`
//      (classic spring penalty — visibly sinks, jitters & tunnels under 1000:1 anvil drops!).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class IpcScenarioKind : std::uint8_t {
  Anvil1000To1Stack = 0,     // 1,500 kg cast-iron anvil onto 5x 1.5 kg thin Al plates + 9-voussoir stone arch!
  ViseSelfFoldSheet = 1,     // 200 kN steel hydraulic vise crushing a 14-segment self-folding copper accordion!
  StickSlipFrictionArch = 2, // Inclined tribology chute (Stribeck stick-slip blocks) + dry-stone locking arch!
  RubbleAvalancheHeap = 3,   // 64 dense faceted granite/concrete rubble blocks piling to angle of repose!
};

enum class IpcContactMode : std::uint8_t {
  IpcBarrierCcd = 0,  // Exact C^2 IPC logarithmic barrier + CCD line-search filter (strict d_min > 0!)
  NaivePenalty = 1,   // Unfiltered linear penalty springs (A/B proof: sinks & tunnels at 1000:1!)
};

enum class IpcBodyMaterial : std::uint8_t {
  CastIronAnvil = 0,
  BrushedAluminum = 1,
  SandstoneVoussoir = 2,
  MachinedSteelJaw = 3,
  AnnealedCopperSheet = 4,
  BronzeSlider = 5,
  GraniteRubble = 6,
  ConcreteBlock = 7,
};

struct IpcRigidBody3D {
  int id = 0;
  IpcBodyMaterial material = IpcBodyMaterial::GraniteRubble;
  bool kinematic = false;
  bool asleep = false;
  double mass_kg = 10.0;
  double inv_mass = 0.1;
  std::array<double, 3> inv_inertia{0.1, 0.1, 0.1};

  // World-space center of mass (m) and half-extents (m)
  double x = 0.0, y = 0.0, z = 0.0;
  double hx = 0.15, hy = 0.15, hz = 0.15;
  // Local Z-pitch / X-roll / Y-yaw Euler angles (rad) + linear & angular velocities
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;

  double peak_contact_stress_mpa = 0.0;
  double slip_speed_ms = 0.0;
  int sleep_frames = 0;
};

struct IpcContactEvent3D {
  double px = 0.0, py = 0.0, pz = 0.0;       // Contact point (world m)
  double nx = 0.0, ny = 1.0, nz = 0.0;       // Unit contact normal (from A to B)
  double tx = 1.0, ty = 0.0, tz = 0.0;       // Unit tangential friction direction
  double gap_mm = 0.0;                       // Signed separation (+mm = IPC clearance, -mm = penetration!)
  double normal_force_kn = 0.0;              // Repulsive normal force magnitude (kN)
  double friction_force_kn = 0.0;            // Tangential Coulomb friction magnitude (kN)
  bool is_sticking = true;                   // true = static friction cone (STICK), false = sliding (SLIP)
};

struct IpcContactConfig {
  IpcScenarioKind scenario = IpcScenarioKind::Anvil1000To1Stack;
  IpcContactMode mode = IpcContactMode::IpcBarrierCcd;
  double d_hat_mm = 4.0;           // IPC barrier activation distance d_hat [1.0 .. 12.0 mm]
  double mu_static = 0.65;         // Static Coulomb friction coefficient mu_s [0.05 .. 1.10]
  double mu_kinetic = 0.42;        // Kinetic Stribeck friction coefficient mu_k [0.03 .. 0.95]
  double mass_ratio = 1000.0;      // Heavy-to-light mass ratio [10 .. 2000] (Anvil scenario)
  double vise_force_kn = 180.0;    // Hydraulic vise clamping force [20 .. 350 kN]
  bool show_contact_forces = true; // Render glowing 3D normal barrier & stick/slip friction needles
};

struct IpcContactSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "1000:1 Heavy Anvil vs 5 Thin Al Plates & Stone Arch";
  std::string solver_label = "IPC C2 Log-Barrier + CCD (Zero Interpenetration)";
  std::string outcome = "IPC BARRIER LOCKED -- ZERO INTERPENETRATION AT 1000:1 MASS RATIO";

  double min_gap_mm = 4.0;              // Minimum signed separation across ALL pairs (>0 = strictly separated!)
  double max_penetration_mm = 0.0;      // Peak overlap (strictly 0.000 mm in IPC CCD mode!)
  double peak_contact_force_kn = 0.0;   // Peak single-pair barrier contact force (kN)
  double total_barrier_energy_j = 0.0;  // Sum of IPC logarithmic barrier potential energy (J)
  double stick_ratio_pct = 100.0;       // % of active contacts currently in Coulomb STICK regime
  double kinetic_energy_j = 0.0;
  double heap_height_m = 0.0;           // Max body top elevation (for Rubble Avalanche / Arch stability)
  double vise_closure_pct = 0.0;        // % closure of hydraulic vise jaws
  bool arch_intact = true;              // Masonry arch keystone held intact by Coulomb friction
  int active_contacts = 0;
  int sticking_contacts = 0;
  int sleeping_bodies = 0;
  int ccd_clamps_total = 0;
  int body_count = 0;
};

struct IpcHistorySample {
  double t_s = 0.0;
  double min_gap_mm = 0.0;
  double max_pen_mm = 0.0;
  double peak_force_kn = 0.0;
  double stick_pct = 100.0;
};

// Reusable exact IPC C^2 Barrier & C^1 Mollified Stribeck Coulomb Friction Primitives (PE 0.4.0 core!)
[[nodiscard]] double ipcBarrierEnergy(double d, double d_hat) noexcept;
[[nodiscard]] double ipcBarrierGrad(double d, double d_hat) noexcept;
[[nodiscard]] double ipcBarrierHess(double d, double d_hat) noexcept;
[[nodiscard]] double ipcFrictionMollifierF1(double v_t, double eps_v) noexcept;
[[nodiscard]] double ipcStribeckMu(double v_t, double mu_s, double mu_k, double v_c = 0.12) noexcept;

[[nodiscard]] IpcScenarioKind parseIpcScenarioKind(std::string_view name) noexcept;
[[nodiscard]] IpcContactMode parseIpcContactMode(std::string_view name) noexcept;

class IpcContactBarrier3DSolver {
 public:
  explicit IpcContactBarrier3DSolver(const IpcContactConfig& cfg = {});

  void reset(const IpcContactConfig& cfg);
  void setMode(IpcContactMode mode);
  void setFriction(double mu_static, double mu_kinetic);
  void setShowForces(bool show) noexcept { cfg_.show_contact_forces = show; }
  void triggerImpactPulse();

  [[nodiscard]] IpcContactSummary step(double dt_s);

  [[nodiscard]] const IpcContactConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const IpcContactSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<IpcRigidBody3D>& bodies() const noexcept { return bodies_; }
  [[nodiscard]] const std::vector<IpcContactEvent3D>& contacts() const noexcept { return contacts_; }
  [[nodiscard]] const std::vector<IpcHistorySample>& history() const noexcept { return history_; }
  [[nodiscard]] double rampAngleRad() const noexcept { return ramp_angle_rad_; }
  [[nodiscard]] double viseJawLeftX() const noexcept { return vise_left_x_; }
  [[nodiscard]] double viseJawRightX() const noexcept { return vise_right_x_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string historyJson() const;

 private:
  struct PairContact {
    int a = -1;       // -1 = static floor / ramp / wall
    int b = -1;
    double px = 0.0, py = 0.0, pz = 0.0;
    double nx = 0.0, ny = 1.0, nz = 0.0;  // Points from A into B
    double gap = 1.0;                      // Signed separation (m): >0 separated, <0 penetrating
  };

  void buildAnvilStackScene();
  void buildViseAccordionScene();
  void buildStickSlipArchScene();
  void buildRubbleAvalancheScene();

  void collectPairContacts(std::vector<PairContact>& out, double detect_margin) const;
  static bool testBoxBoxContact(const IpcRigidBody3D& a, const IpcRigidBody3D& b, double margin, PairContact& out);
  void enforceStaticAndPairCcd(
      const std::vector<std::array<double, 3>>& prev_pos,
      const std::vector<std::array<double, 3>>& prev_rot,
      double d_hat_m);
  void solveHingeConstraints(double dt);
  void updateSummary();

  IpcContactConfig cfg_{};
  IpcContactSummary summary_{};
  std::vector<IpcRigidBody3D> bodies_;
  std::vector<std::pair<int, int>> accordion_hinges_;
  std::vector<IpcContactEvent3D> contacts_;
  std::vector<IpcHistorySample> history_;

  double time_s_ = 0.0;
  double ramp_angle_rad_ = 0.40;  // ~23 deg tribology ramp
  double vise_left_x_ = -0.78;
  double vise_right_x_ = 0.78;
  double vise_init_half_ = 0.78;
  int ccd_clamps_ = 0;
  double max_pen_ever_mm_ = 0.0;
  double min_gap_live_mm_ = 4.0;
};

}  // namespace ms

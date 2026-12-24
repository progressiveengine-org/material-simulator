// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"

namespace ms {

enum class Maxwell3DPreset : std::uint8_t {
  InductionBilletHeating = 0,  // 3D AC copper coil -> Yee eddy currents -> skin-effect Joule melting of 3D steel billet
  RailgunLorentzLaunch = 1,    // Twin 3D rails + mega-ampere pulse -> 3D J x B Lorentz acceleration of armature projectile
  PicElectronBeam3D = 2,       // True 3D Yee FDTD + Boris Particle-in-Cell (PIC) relativistic electron beam & self-fields
};

struct PicParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double q_c = -1.602176634e-19;
  double m_kg = 9.1093837015e-31;
  double macro_weight = 1.0e8;
  bool active = true;
};

struct Maxwell3DConfig {
  Maxwell3DPreset preset = Maxwell3DPreset::InductionBilletHeating;
  int nx = 18;
  int ny = 16;
  int nz = 16;
  double dx_m = 0.008;                    // 8 mm 3D Yee cell pitch -> 144 x 128 x 128 mm domain
  double drive_current_ka = 120.0;        // Coil / Railgun current amplitude [kA]
  double frequency_khz = 35.0;            // AC induction coil frequency [kHz]
  double billet_sigma_s_m = 4.5e6;        // Electrical conductivity of metal workpiece [S/m]
  double billet_melt_k = 1793.15;         // Melting threshold [K]
  double guide_bz_mt = 45.0;              // External guide/deflection B_z for 3D PIC mode [mT]
  SimulationMode mode = SimulationMode::RealTime;
};

struct Maxwell3DSummary {
  double sim_time_s = 0.0;
  double max_e_field_v_m = 0.0;
  double max_b_field_t = 0.0;
  double em_energy_j = 0.0;
  double skin_depth_mm = 0.0;             // Analytical electromagnetic skin depth delta = sqrt(2/(w*mu*sigma))
  double peak_billet_temp_k = PhysicalInvariants::kDefaultAmbientK;
  std::size_t molten_voxels = 0;
  double lorentz_force_kn = 0.0;          // 3D Railgun J x B launch thrust [kN]
  double armature_speed_m_s = 0.0;        // 3D Railgun projectile speed [m/s]
  double armature_pos_mm = 0.0;
  double pic_beam_deflection_mm = 0.0;    // 3D PIC electron beam lateral deflection [mm]
  std::size_t active_pic_particles = 0;
  int yee_steps_executed = 0;
};

/// Full 3D Staggered Yee-Grid Maxwell FDTD Solver (`Ex, Ey, Ez, Hx, Hy, Hz`) with 1st-order Mur ABC,
/// coupled with:
///   (a) 3D AC Induction Coil Eddy-Current Joule Heating & Melting (`Q = sigma |E|^2` + 3D Fourier diffusion),
///   (b) 3D Electromagnetic Railgun Lorentz Launch (`F = J x B` + armature kinematics & heating),
///   (c) True 3D Relativistic Boris Particle-in-Cell (`PIC`) charged beam with self-consistent `J_PIC` deposition.
class Maxwell3DPicInductionSolver {
 public:
  explicit Maxwell3DPicInductionSolver(const Maxwell3DConfig& cfg = {});

  void configure(const Maxwell3DConfig& cfg);
  void reset();

  /// Advances 3D Yee Maxwell FDTD + coupled thermal / railgun / PIC physics.
  /// `n_yee_steps` executes exact Courant-stable 3D curl updates; in Induction & Railgun modes
  /// `macro_dt_s` advances coupled heat conduction and armature launch kinematics.
  Maxwell3DSummary step(int n_yee_steps = 8, double macro_dt_s = 0.05);

  /// Packs active billet/rail/PIC 3D visualization points into `[x, y, z, scalar_norm, kind]` (5 floats/pt).
  /// `kind`: 0=metal billet voxel (scalar=temp norm), 1=induction coil/rail, 2=PIC particle/armature, 3=EM field probe.
  [[nodiscard]] std::size_t packStateForRender(float* out_buf, std::size_t max_items) const noexcept;

  [[nodiscard]] const Maxwell3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] int nx() const noexcept { return cfg_.nx; }
  [[nodiscard]] int ny() const noexcept { return cfg_.ny; }
  [[nodiscard]] int nz() const noexcept { return cfg_.nz; }
  [[nodiscard]] double dx() const noexcept { return cfg_.dx_m; }
  [[nodiscard]] double cellTempK(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] double cellEMag(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] double cellBMag(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] std::uint8_t cellMaterialTag(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] const std::vector<PicParticle3D>& picParticles() const noexcept { return pic_; }
  [[nodiscard]] const Maxwell3DSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  [[nodiscard]] inline std::size_t idx(int ix, int iy, int iz) const noexcept {
    return static_cast<std::size_t>((iz * cfg_.ny + iy) * cfg_.nx + ix);
  }
  void stepYee3D(double dt_em);
  void stepInductionThermal3D(double macro_dt_s);
  void stepRailgunMechanics(double macro_dt_s);
  void stepPicBoris3D(double dt_pic);
  [[nodiscard]] Maxwell3DSummary summarize(int yee_steps) const noexcept;

  Maxwell3DConfig cfg_;
  double dt_em_ = 1.0e-11;
  double em_time_s_ = 0.0;
  double macro_time_s_ = 0.0;
  int total_yee_steps_ = 0;

  // Full 3D Yee fields
  std::vector<double> Ex_, Ey_, Ez_;
  std::vector<double> Hx_, Hy_, Hz_;
  std::vector<double> Jx_, Jy_, Jz_;
  std::vector<double> sigma_;        // Cell electrical conductivity [S/m]
  std::vector<std::uint8_t> mat_tag_; // 0=air, 1=billet/armature metal, 2=copper coil/rails

  // 3D thermal field for induction eddy heating & melting
  std::vector<double> temp_k_;
  std::vector<double> temp_next_k_;

  // Railgun state
  double armature_x_m_ = 0.024;
  double armature_vx_m_s_ = 0.0;
  double peak_armature_v_m_s_ = 0.0;
  double last_lorentz_n_ = 0.0;

  // 3D PIC macroparticles
  std::vector<PicParticle3D> pic_;
  Maxwell3DSummary last_summary_{};
};

[[nodiscard]] Maxwell3DPreset parseMaxwell3DPreset(std::string_view preset_id) noexcept;

}  // namespace ms

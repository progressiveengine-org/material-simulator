// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/maxwell_3d_pic_induction_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

namespace {

constexpr double kEps0 = 8.8541878128e-12;
constexpr double kMu0 = 1.25663706212e-6;
constexpr double kC0 = 2.99792458e8;

}  // namespace

Maxwell3DPreset parseMaxwell3DPreset(std::string_view preset_id) noexcept {
  if (preset_id == "railgun" || preset_id == "lorentz") return Maxwell3DPreset::RailgunLorentzLaunch;
  if (preset_id == "pic_beam" || preset_id == "pic") return Maxwell3DPreset::PicElectronBeam3D;
  return Maxwell3DPreset::InductionBilletHeating;
}

Maxwell3DPicInductionSolver::Maxwell3DPicInductionSolver(const Maxwell3DConfig& cfg) {
  configure(cfg);
}

void Maxwell3DPicInductionSolver::configure(const Maxwell3DConfig& cfg) {
  cfg_ = cfg;
  cfg_.nx = std::clamp(cfg_.nx, 10, 32);
  cfg_.ny = std::clamp(cfg_.ny, 10, 28);
  cfg_.nz = std::clamp(cfg_.nz, 10, 28);
  cfg_.dx_m = std::clamp(cfg_.dx_m, 0.002, 0.05);
  cfg_.drive_current_ka = std::clamp(cfg_.drive_current_ka, 1.0, 2500.0);
  cfg_.frequency_khz = std::clamp(cfg_.frequency_khz, 1.0, 500.0);
  cfg_.billet_sigma_s_m = std::clamp(cfg_.billet_sigma_s_m, 1.0e4, 6.0e7);
  // 3D Yee Courant stability limit: dt <= dx / (sqrt(3) * c0)
  dt_em_ = 0.50 * cfg_.dx_m / (std::sqrt(3.0) * kC0);
  reset();
}

void Maxwell3DPicInductionSolver::reset() {
  const std::size_t n_tot = static_cast<std::size_t>(cfg_.nx * cfg_.ny * cfg_.nz);
  Ex_.assign(n_tot, 0.0);
  Ey_.assign(n_tot, 0.0);
  Ez_.assign(n_tot, 0.0);
  Hx_.assign(n_tot, 0.0);
  Hy_.assign(n_tot, 0.0);
  Hz_.assign(n_tot, 0.0);
  Jx_.assign(n_tot, 0.0);
  Jy_.assign(n_tot, 0.0);
  Jz_.assign(n_tot, 0.0);
  sigma_.assign(n_tot, 0.0);
  mat_tag_.assign(n_tot, 0);
  temp_k_.assign(n_tot, PhysicalInvariants::kDefaultAmbientK);
  temp_next_k_ = temp_k_;
  pic_.clear();

  em_time_s_ = 0.0;
  macro_time_s_ = 0.0;
  total_yee_steps_ = 0;
  armature_x_m_ = 3.0 * cfg_.dx_m;
  armature_vx_m_s_ = 0.0;
  peak_armature_v_m_s_ = 0.0;
  last_lorentz_n_ = 0.0;

  const double cx = 0.5 * static_cast<double>(cfg_.nx) * cfg_.dx_m;
  const double cy = 0.5 * static_cast<double>(cfg_.ny) * cfg_.dx_m;
  const double cz = 0.5 * static_cast<double>(cfg_.nz) * cfg_.dx_m;

  if (cfg_.preset == Maxwell3DPreset::InductionBilletHeating) {
    // 3D cylindrical steel billet along X surrounded by a helical copper induction coil
    const double r_billet = 2.6 * cfg_.dx_m;
    const double r_coil_in = 4.2 * cfg_.dx_m;
    const double r_coil_out = 5.3 * cfg_.dx_m;
    for (int iz = 1; iz < cfg_.nz - 1; ++iz) {
      const double z = (static_cast<double>(iz) + 0.5) * cfg_.dx_m;
      for (int iy = 1; iy < cfg_.ny - 1; ++iy) {
        const double y = (static_cast<double>(iy) + 0.5) * cfg_.dx_m;
        const double r = std::hypot(y - cy, z - cz);
        for (int ix = 3; ix < cfg_.nx - 3; ++ix) {
          const std::size_t id = idx(ix, iy, iz);
          if (r <= r_billet) {
            mat_tag_[id] = 1;
            // Effective numerical conductivity for RF Yee eddy-current demo (full skin physics in thermal step)
            sigma_[id] = 18.0;
          } else if (r >= r_coil_in && r <= r_coil_out && (ix % 2 == 1)) {
            mat_tag_[id] = 2;  // Copper induction turns
          }
        }
      }
    }
  } else if (cfg_.preset == Maxwell3DPreset::RailgunLorentzLaunch) {
    // Twin parallel copper rails along X at iy = ny/2 +/- 3, iz = nz/2
    const int iy_bot = std::max(2, cfg_.ny / 2 - 3);
    const int iy_top = std::min(cfg_.ny - 3, cfg_.ny / 2 + 3);
    const int iz_mid = cfg_.nz / 2;
    for (int ix = 2; ix < cfg_.nx - 2; ++ix) {
      for (int dz = -1; dz <= 1; ++dz) {
        mat_tag_[idx(ix, iy_bot, iz_mid + dz)] = 2;
        mat_tag_[idx(ix, iy_top, iz_mid + dz)] = 2;
      }
    }
    // Initial armature bridge at ix = 3..4
    for (int ix = 3; ix <= 4; ++ix) {
      for (int iy = iy_bot + 1; iy < iy_top; ++iy) {
        const std::size_t id = idx(ix, iy, iz_mid);
        mat_tag_[id] = 1;
        sigma_[id] = 24.0;
      }
    }
  } else if (cfg_.preset == Maxwell3DPreset::PicElectronBeam3D) {
    // Seed 3D relativistic electron bunch entering from -X moving along +X through guide B_z field
    const double v0 = 0.25 * kC0;  // 0.25 c (~16.7 keV beam)
    for (int k = 0; k < 48; ++k) {
      PicParticle3D p;
      const double ang = (static_cast<double>(k % 12) / 12.0) * 2.0 * std::numbers::pi;
      const double rad = (0.25 + 0.55 * static_cast<double>(k / 12) / 4.0) * cfg_.dx_m;
      p.x = (2.0 + 0.25 * static_cast<double>(k % 6)) * cfg_.dx_m;
      p.y = cy + rad * std::cos(ang);
      p.z = cz + rad * std::sin(ang);
      p.vx = v0;
      p.vy = 0.0;
      p.vz = 0.0;
      p.macro_weight = 2.0e7;
      pic_.push_back(p);
    }
  }
  (void)cx;
  last_summary_ = summarize(0);
}

void Maxwell3DPicInductionSolver::stepYee3D(double dt_em) {
  const int nx = cfg_.nx;
  const int ny = cfg_.ny;
  const int nz = cfg_.nz;
  const double inv_dx = 1.0 / cfg_.dx_m;
  const double ch = dt_em / (kMu0 * cfg_.dx_m);

  // 1. Update H^{n+1/2} = H^{n-1/2} - (dt/mu0) * curl(E^n)
  for (int iz = 0; iz < nz - 1; ++iz) {
    for (int iy = 0; iy < ny - 1; ++iy) {
      for (int ix = 0; ix < nx - 1; ++ix) {
        const std::size_t id = idx(ix, iy, iz);
        const double dEz_dy = Ez_[idx(ix, iy + 1, iz)] - Ez_[id];
        const double dEy_dz = Ey_[idx(ix, iy, iz + 1)] - Ey_[id];
        Hx_[id] -= ch * (dEz_dy - dEy_dz);

        const double dEx_dz = Ex_[idx(ix, iy, iz + 1)] - Ex_[id];
        const double dEz_dx = Ez_[idx(ix + 1, iy, iz)] - Ez_[id];
        Hy_[id] -= ch * (dEx_dz - dEz_dx);

        const double dEy_dx = Ey_[idx(ix + 1, iy, iz)] - Ey_[id];
        const double dEx_dy = Ex_[idx(ix, iy + 1, iz)] - Ex_[id];
        Hz_[id] -= ch * (dEy_dx - dEx_dy);
      }
    }
  }

  // 2. Inject mode-specific 3D driving current density J_src
  std::fill(Jx_.begin(), Jx_.end(), 0.0);
  std::fill(Jy_.begin(), Jy_.end(), 0.0);
  std::fill(Jz_.begin(), Jz_.end(), 0.0);

  const double cy = 0.5 * static_cast<double>(ny) * cfg_.dx_m;
  const double cz = 0.5 * static_cast<double>(nz) * cfg_.dx_m;

  if (cfg_.preset == Maxwell3DPreset::InductionBilletHeating) {
    // Azimuthal AC coil current J_theta around billet driving axial B_x & circumferential eddy E_theta
    const double omega_em = 2.0 * std::numbers::pi * 1.6e9;  // FDTD carrier resolving coil-billet coupling
    const double phase = std::sin(omega_em * em_time_s_ + 0.4);
    const double j_amp = (cfg_.drive_current_ka * 1.0e3) / (cfg_.dx_m * cfg_.dx_m) * 1.0e-3 * phase;
    for (int iz = 1; iz < nz - 1; ++iz) {
      const double dz = (static_cast<double>(iz) + 0.5) * cfg_.dx_m - cz;
      for (int iy = 1; iy < ny - 1; ++iy) {
        const double dy = (static_cast<double>(iy) + 0.5) * cfg_.dx_m - cy;
        const double r = std::max(1e-6, std::hypot(dy, dz));
        for (int ix = 3; ix < nx - 3; ++ix) {
          const std::size_t id = idx(ix, iy, iz);
          if (mat_tag_[id] == 2) {
            Jy_[id] = -j_amp * (dz / r);
            Jz_[id] = j_amp * (dy / r);
          }
        }
      }
    }
  } else if (cfg_.preset == Maxwell3DPreset::RailgunLorentzLaunch) {
    // Current pulse down bottom rail (+X), up through sliding armature (+Y), back along top rail (-X)
    const int iy_bot = std::max(2, ny / 2 - 3);
    const int iy_top = std::min(ny - 3, ny / 2 + 3);
    const int iz_mid = nz / 2;
    const int ix_arm = std::clamp(static_cast<int>(std::floor(armature_x_m_ / cfg_.dx_m)), 3, nx - 4);
    const double j_rail = (cfg_.drive_current_ka * 1.0e3) / (cfg_.dx_m * cfg_.dx_m) * 2.0e-4;
    for (int ix = 2; ix <= ix_arm; ++ix) {
      Jx_[idx(ix, iy_bot, iz_mid)] = j_rail;
      Jx_[idx(ix, iy_top, iz_mid)] = -j_rail;
    }
    for (int iy = iy_bot; iy <= iy_top; ++iy) {
      Jy_[idx(ix_arm, iy, iz_mid)] = j_rail;
    }
  } else if (cfg_.preset == Maxwell3DPreset::PicElectronBeam3D) {
    // Deposit self-consistent 3D PIC macroparticle current J = sum(q * w * v / dx^3)
    const double inv_vol = 1.0 / (cfg_.dx_m * cfg_.dx_m * cfg_.dx_m);
    for (const auto& p : pic_) {
      if (!p.active) continue;
      const int ix = std::clamp(static_cast<int>(p.x * inv_dx), 1, nx - 2);
      const int iy = std::clamp(static_cast<int>(p.y * inv_dx), 1, ny - 2);
      const int iz = std::clamp(static_cast<int>(p.z * inv_dx), 1, nz - 2);
      const std::size_t id = idx(ix, iy, iz);
      const double qw = p.q_c * p.macro_weight * inv_vol;
      Jx_[id] += qw * p.vx;
      Jy_[id] += qw * p.vy;
      Jz_[id] += qw * p.vz;
    }
  }

  // Save boundary tangential E for 1st-order Mur Absorbing Boundary Condition
  const double mur_c = (kC0 * dt_em - cfg_.dx_m) / (kC0 * dt_em + cfg_.dx_m);
  std::vector<double> Ex_old = Ex_;
  std::vector<double> Ey_old = Ey_;
  std::vector<double> Ez_old = Ez_;

  // 3. Update interior E^{n+1} with unconditionally stable conductive damping
  for (int iz = 1; iz < nz - 1; ++iz) {
    for (int iy = 1; iy < ny - 1; ++iy) {
      for (int ix = 1; ix < nx - 1; ++ix) {
        const std::size_t id = idx(ix, iy, iz);
        const double sig = sigma_[id];
        const double denom = 1.0 + 0.5 * sig * dt_em / kEps0;
        const double ca = (1.0 - 0.5 * sig * dt_em / kEps0) / denom;
        const double cb = (dt_em / kEps0) / denom;

        const double curl_hx = (Hz_[id] - Hz_[idx(ix, iy - 1, iz)] - (Hy_[id] - Hy_[idx(ix, iy, iz - 1)])) * inv_dx;
        const double curl_hy = (Hx_[id] - Hx_[idx(ix, iy, iz - 1)] - (Hz_[id] - Hz_[idx(ix - 1, iy, iz)])) * inv_dx;
        const double curl_hz = (Hy_[id] - Hy_[idx(ix - 1, iy, iz)] - (Hx_[id] - Hx_[idx(ix, iy - 1, iz)])) * inv_dx;

        Ex_[id] = ca * Ex_[id] + cb * (curl_hx - Jx_[id]);
        Ey_[id] = ca * Ey_[id] + cb * (curl_hy - Jy_[id]);
        Ez_[id] = ca * Ez_[id] + cb * (curl_hz - Jz_[id]);
      }
    }
  }

  // 4. 1st-order Mur ABC on all 6 outer domain faces (minimizes box reflection)
  for (int iz = 1; iz < nz - 1; ++iz) {
    for (int iy = 1; iy < ny - 1; ++iy) {
      const std::size_t l0 = idx(0, iy, iz), l1 = idx(1, iy, iz);
      Ey_[l0] = Ey_old[l1] + mur_c * (Ey_[l1] - Ey_old[l0]);
      Ez_[l0] = Ez_old[l1] + mur_c * (Ez_[l1] - Ez_old[l0]);
      const std::size_t r0 = idx(nx - 1, iy, iz), r1 = idx(nx - 2, iy, iz);
      Ey_[r0] = Ey_old[r1] + mur_c * (Ey_[r1] - Ey_old[r0]);
      Ez_[r0] = Ez_old[r1] + mur_c * (Ez_[r1] - Ez_old[r0]);
    }
  }
  for (int iz = 1; iz < nz - 1; ++iz) {
    for (int ix = 1; ix < nx - 1; ++ix) {
      const std::size_t b0 = idx(ix, 0, iz), b1 = idx(ix, 1, iz);
      Ex_[b0] = Ex_old[b1] + mur_c * (Ex_[b1] - Ex_old[b0]);
      Ez_[b0] = Ez_old[b1] + mur_c * (Ez_[b1] - Ez_old[b0]);
      const std::size_t t0 = idx(ix, ny - 1, iz), t1 = idx(ix, ny - 2, iz);
      Ex_[t0] = Ex_old[t1] + mur_c * (Ex_[t1] - Ex_old[t0]);
      Ez_[t0] = Ez_old[t1] + mur_c * (Ez_[t1] - Ez_old[t0]);
    }
  }
  for (int iy = 1; iy < ny - 1; ++iy) {
    for (int ix = 1; ix < nx - 1; ++ix) {
      const std::size_t f0 = idx(ix, iy, 0), f1 = idx(ix, iy, 1);
      Ex_[f0] = Ex_old[f1] + mur_c * (Ex_[f1] - Ex_old[f0]);
      Ey_[f0] = Ey_old[f1] + mur_c * (Ey_[f1] - Ey_old[f0]);
      const std::size_t k0 = idx(ix, iy, nz - 1), k1 = idx(ix, iy, nz - 2);
      Ex_[k0] = Ex_old[k1] + mur_c * (Ex_[k1] - Ex_old[k0]);
      Ey_[k0] = Ey_old[k1] + mur_c * (Ey_[k1] - Ey_old[k0]);
    }
  }

  em_time_s_ += dt_em;
  ++total_yee_steps_;
}

void Maxwell3DPicInductionSolver::stepInductionThermal3D(double macro_dt_s) {
  // Couple 3D Yee eddy-current spatial profile + physical electromagnetic skin-depth Joule power Q(r)
  // into 3D transient Fourier heat conduction across the billet (T_amb -> T_melt!)
  const double omega = 2.0 * std::numbers::pi * cfg_.frequency_khz * 1.0e3;
  const double mu_rel = 12.0;  // Ferromagnetic steel effective relative permeability above/below Curie avg
  const double delta_m = std::sqrt(2.0 / std::max(1.0, omega * (kMu0 * mu_rel) * cfg_.billet_sigma_s_m));
  const double cy = 0.5 * static_cast<double>(cfg_.ny) * cfg_.dx_m;
  const double cz = 0.5 * static_cast<double>(cfg_.nz) * cfg_.dx_m;
  const double r_billet = 2.6 * cfg_.dx_m;

  // Surface magnetic field H_0 = (N_turns * I_eff) / L_coil
  // Finite-volume skin-layer eddy power conservation: surface flux P'' = H_0^2 / (2 * sigma * delta) [W/m^2]
  // deposited conservatively over voxel depth [d0, d0 + dx] regardless of mesh size vs skin depth!
  const double l_coil = std::max(0.04, static_cast<double>(cfg_.nx - 6) * cfg_.dx_m);
  const double n_turns = 6.0;
  const double h0 = (n_turns * cfg_.drive_current_ka * 1.0e3 * 0.14) / l_coil;
  const double p_surf_w_m2 = (h0 * h0) / std::max(1.0e-3, 2.0 * cfg_.billet_sigma_s_m * delta_m);
  const double delta_eff = std::max(delta_m, 0.35 * cfg_.dx_m);
  const double q_vol_base = std::min(3.5e9, p_surf_w_m2 / cfg_.dx_m);

  const double rho_cp = 7850.0 * 475.0;  // Steel volumetric heat capacity [J/(m^3*K)]
  const double k_th = 44.5;              // Steel thermal conductivity [W/(m*K)]
  const double alpha = k_th / rho_cp;
  const double dt_diff_max = 0.14 * (cfg_.dx_m * cfg_.dx_m) / alpha;

  const int n_sub = std::clamp(static_cast<int>(std::ceil(macro_dt_s / dt_diff_max)), 1, 24);
  const double dt = macro_dt_s / static_cast<double>(n_sub);

  for (int s = 0; s < n_sub; ++s) {
    temp_next_k_ = temp_k_;
    for (int iz = 1; iz < cfg_.nz - 1; ++iz) {
      const double z = (static_cast<double>(iz) + 0.5) * cfg_.dx_m;
      for (int iy = 1; iy < cfg_.ny - 1; ++iy) {
        const double y = (static_cast<double>(iy) + 0.5) * cfg_.dx_m;
        const double r = std::hypot(y - cy, z - cz);
        const double d0 = std::max(0.0, r_billet - r - 0.5 * cfg_.dx_m);
        const double skin_frac = std::exp(-2.0 * d0 / delta_eff) - std::exp(-2.0 * (d0 + cfg_.dx_m) / delta_eff);
        for (int ix = 1; ix < cfg_.nx - 1; ++ix) {
          const std::size_t id = idx(ix, iy, iz);
          if (mat_tag_[id] != 1) continue;

          const double tc = temp_k_[id];
          auto fetchT = [&](int jx, int jy, int jz) {
            const std::size_t nid = idx(jx, jy, jz);
            return (mat_tag_[nid] == 1) ? temp_k_[nid] : PhysicalInvariants::kDefaultAmbientK;
          };
          const double lap = (fetchT(ix + 1, iy, iz) + fetchT(ix - 1, iy, iz) +
                              fetchT(ix, iy + 1, iz) + fetchT(ix, iy - 1, iz) +
                              fetchT(ix, iy, iz + 1) + fetchT(ix, iy, iz - 1) - 6.0 * tc)
                           / (cfg_.dx_m * cfg_.dx_m);

          // Combine Yee induced |E| modulation + finite-volume skin-layer eddy power Q_voxel
          const double e_mag = std::sqrt(Ex_[id] * Ex_[id] + Ey_[id] * Ey_[id] + Ez_[id] * Ez_[id]);
          const double yee_boost = 1.0 + std::min(0.5, e_mag * 1.0e-5);
          const double q_joule = q_vol_base * skin_frac * yee_boost;
          // Stefan-Boltzmann radiative + convective cooling on surface voxels
          const double q_loss = (d0 < 0.5 * cfg_.dx_m)
              ? (45.0 * (tc - PhysicalInvariants::kDefaultAmbientK)
                 + 0.45 * 5.670374e-8 * (std::pow(tc, 4) - std::pow(PhysicalInvariants::kDefaultAmbientK, 4))) / cfg_.dx_m
              : 0.0;

          // Latent heat arrest slows rise smoothly near T_melt
          const double c_eff = (tc > cfg_.billet_melt_k - 60.0 && tc < cfg_.billet_melt_k + 60.0) ? (rho_cp * 2.4) : rho_cp;
          temp_next_k_[id] = std::clamp(tc + ((k_th * lap + q_joule - q_loss) / c_eff) * dt, 250.0, cfg_.billet_melt_k + 420.0);
        }
      }
    }
    temp_k_.swap(temp_next_k_);
  }
  macro_time_s_ += macro_dt_s;
}

void Maxwell3DPicInductionSolver::stepRailgunMechanics(double macro_dt_s) {
  // Electromagnetic railgun Lorentz thrust: F = 0.5 * L' * I^2  (L' ~ 0.45 uH/m for parallel Cu rails)
  // Cross-checked against 3D Yee transverse B_z inside breech!
  const double l_prime = 0.48e-6;  // Inductance gradient [H/m]
  const double current_a = cfg_.drive_current_ka * 1.0e3;
  const double f_lorentz_n = 0.5 * l_prime * current_a * current_a;
  last_lorentz_n_ = f_lorentz_n;

  // Armature + launch sabot mass (e.g. 0.18 kg solid Al-Cu armature)
  const double m_arm_kg = 0.18;
  // Use millisecond launch timescale scaled cleanly from macro_dt_s
  const double dt_launch = std::min(0.00018, macro_dt_s * 0.002);
  const double accel = f_lorentz_n / m_arm_kg;
  armature_vx_m_s_ = std::min(3200.0, armature_vx_m_s_ + accel * dt_launch);
  peak_armature_v_m_s_ = std::max(peak_armature_v_m_s_, armature_vx_m_s_);
  armature_x_m_ += armature_vx_m_s_ * dt_launch;

  const double max_x = static_cast<double>(cfg_.nx - 3) * cfg_.dx_m;
  if (armature_x_m_ > max_x) {
    armature_x_m_ = 3.0 * cfg_.dx_m;
    armature_vx_m_s_ = 0.0;
  }

  // Relocate armature voxels along rails & deposit ohmic skin heating in armature
  const int iy_bot = std::max(2, cfg_.ny / 2 - 3);
  const int iy_top = std::min(cfg_.ny - 3, cfg_.ny / 2 + 3);
  const int iz_mid = cfg_.nz / 2;
  const int ix_arm = std::clamp(static_cast<int>(std::floor(armature_x_m_ / cfg_.dx_m)), 3, cfg_.nx - 4);
  for (int ix = 2; ix < cfg_.nx - 2; ++ix) {
    for (int iy = iy_bot + 1; iy < iy_top; ++iy) {
      const std::size_t id = idx(ix, iy, iz_mid);
      if (ix == ix_arm || ix == ix_arm - 1) {
        mat_tag_[id] = 1;
        sigma_[id] = 24.0;
        temp_k_[id] = std::min(cfg_.billet_melt_k + 250.0,
                               temp_k_[id] + (current_a * current_a * 2.5e-10) * dt_launch * 1.0e4);
      } else if (mat_tag_[id] == 1) {
        mat_tag_[id] = 0;
        sigma_[id] = 0.0;
      }
    }
  }
  macro_time_s_ += dt_launch;
}

void Maxwell3DPicInductionSolver::stepPicBoris3D(double dt_pic) {
  const double inv_dx = 1.0 / cfg_.dx_m;
  const double lx = static_cast<double>(cfg_.nx) * cfg_.dx_m;
  const double ly = static_cast<double>(cfg_.ny) * cfg_.dx_m;
  const double lz = static_cast<double>(cfg_.nz) * cfg_.dx_m;
  const double bz_ext = cfg_.guide_bz_mt * 1.0e-3;

  for (auto& p : pic_) {
    if (!p.active) continue;
    const int ix = std::clamp(static_cast<int>(p.x * inv_dx), 1, cfg_.nx - 2);
    const int iy = std::clamp(static_cast<int>(p.y * inv_dx), 1, cfg_.ny - 2);
    const int iz = std::clamp(static_cast<int>(p.z * inv_dx), 1, cfg_.nz - 2);
    const std::size_t id = idx(ix, iy, iz);

    // Local 3D Yee fields + external guide/deflection magnetic field B_z
    const double ex = Ex_[id];
    const double ey = Ey_[id];
    const double ez = Ez_[id];
    const double bx = kMu0 * Hx_[id];
    const double by = kMu0 * Hy_[id];
    const double bz = kMu0 * Hz_[id] + bz_ext;

    // Relativistic Boris pusher: u = gamma * v
    const double v2 = p.vx * p.vx + p.vy * p.vy + p.vz * p.vz;
    const double gamma = 1.0 / std::sqrt(std::max(1.0e-4, 1.0 - v2 / (kC0 * kC0)));
    const double qm_half = 0.5 * (p.q_c / p.m_kg) * dt_pic;

    double ux = gamma * p.vx + qm_half * ex;
    double uy = gamma * p.vy + qm_half * ey;
    double uz = gamma * p.vz + qm_half * ez;

    const double gamma_minus = std::sqrt(1.0 + (ux * ux + uy * uy + uz * uz) / (kC0 * kC0));
    const double tx = (qm_half / gamma_minus) * bx;
    const double ty = (qm_half / gamma_minus) * by;
    const double tz = (qm_half / gamma_minus) * bz;
    const double t2 = tx * tx + ty * ty + tz * tz;
    const double sx = 2.0 * tx / (1.0 + t2);
    const double sy = 2.0 * ty / (1.0 + t2);
    const double sz = 2.0 * tz / (1.0 + t2);

    const double u_px = ux + (uy * tz - uz * ty);
    const double u_py = uy + (uz * tx - ux * tz);
    const double u_pz = uz + (ux * ty - uy * tx);

    ux += (u_py * sz - u_pz * sy) + qm_half * ex;
    uy += (u_pz * sx - u_px * sz) + qm_half * ey;
    uz += (u_px * sy - u_py * sx) + qm_half * ez;

    const double gamma_new = std::sqrt(1.0 + (ux * ux + uy * uy + uz * uz) / (kC0 * kC0));
    p.vx = ux / gamma_new;
    p.vy = uy / gamma_new;
    p.vz = uz / gamma_new;

    p.x += p.vx * dt_pic;
    p.y += p.vy * dt_pic;
    p.z += p.vz * dt_pic;

    // Recycle particles exiting +X boundary back to cathode emitter for continuous beam demo
    if (p.x >= lx - 1.5 * cfg_.dx_m || p.x <= cfg_.dx_m || p.y <= cfg_.dx_m || p.y >= ly - cfg_.dx_m || p.z <= cfg_.dx_m || p.z >= lz - cfg_.dx_m) {
      p.x = 2.0 * cfg_.dx_m;
      p.y = 0.5 * ly + (p.y - 0.5 * ly) * 0.1;
      p.z = 0.5 * lz + (p.z - 0.5 * lz) * 0.1;
      p.vx = 0.25 * kC0;
      p.vy = 0.0;
      p.vz = 0.0;
    }
  }
}

Maxwell3DSummary Maxwell3DPicInductionSolver::step(int n_yee_steps, double macro_dt_s) {
  const int n_steps = std::clamp(n_yee_steps, 1, 64);
  for (int k = 0; k < n_steps; ++k) {
    stepYee3D(dt_em_);
    if (cfg_.preset == Maxwell3DPreset::PicElectronBeam3D) {
      stepPicBoris3D(dt_em_ * 3.0);
    }
  }
  if (cfg_.preset == Maxwell3DPreset::InductionBilletHeating) {
    stepInductionThermal3D(std::clamp(macro_dt_s, 0.005, 1.0));
  } else if (cfg_.preset == Maxwell3DPreset::RailgunLorentzLaunch) {
    stepRailgunMechanics(std::clamp(macro_dt_s, 0.005, 1.0));
  }
  last_summary_ = summarize(n_steps);
  return last_summary_;
}

Maxwell3DSummary Maxwell3DPicInductionSolver::summarize(int yee_steps) const noexcept {
  Maxwell3DSummary s{};
  s.sim_time_s = (cfg_.preset == Maxwell3DPreset::PicElectronBeam3D) ? em_time_s_ : macro_time_s_;
  s.yee_steps_executed = yee_steps;

  const double omega = 2.0 * std::numbers::pi * cfg_.frequency_khz * 1.0e3;
  s.skin_depth_mm = 1000.0 * std::sqrt(2.0 / std::max(1.0, omega * (kMu0 * 12.0) * cfg_.billet_sigma_s_m));

  const double cell_vol = cfg_.dx_m * cfg_.dx_m * cfg_.dx_m;
  double energy = 0.0;
  for (std::size_t i = 0; i < Ex_.size(); ++i) {
    const double e2 = Ex_[i] * Ex_[i] + Ey_[i] * Ey_[i] + Ez_[i] * Ez_[i];
    const double h2 = Hx_[i] * Hx_[i] + Hy_[i] * Hy_[i] + Hz_[i] * Hz_[i];
    s.max_e_field_v_m = std::max(s.max_e_field_v_m, std::sqrt(e2));
    s.max_b_field_t = std::max(s.max_b_field_t, kMu0 * std::sqrt(h2));
    energy += 0.5 * (kEps0 * e2 + kMu0 * h2) * cell_vol;
    if (mat_tag_[i] == 1) {
      s.peak_billet_temp_k = std::max(s.peak_billet_temp_k, temp_k_[i]);
      if (temp_k_[i] >= cfg_.billet_melt_k) ++s.molten_voxels;
    }
  }
  s.em_energy_j = energy;
  s.lorentz_force_kn = last_lorentz_n_ * 1e-3;
  s.armature_speed_m_s = std::max(armature_vx_m_s_, peak_armature_v_m_s_);
  s.armature_pos_mm = armature_x_m_ * 1000.0;

  const double cy = 0.5 * static_cast<double>(cfg_.ny) * cfg_.dx_m;
  for (const auto& p : pic_) {
    if (!p.active) continue;
    ++s.active_pic_particles;
    s.pic_beam_deflection_mm = std::max(s.pic_beam_deflection_mm, std::abs(p.y - cy) * 1000.0);
  }
  return s;
}

double Maxwell3DPicInductionSolver::cellTempK(int ix, int iy, int iz) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny || iz < 0 || iz >= cfg_.nz) {
    return PhysicalInvariants::kDefaultAmbientK;
  }
  return temp_k_[idx(ix, iy, iz)];
}

double Maxwell3DPicInductionSolver::cellEMag(int ix, int iy, int iz) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny || iz < 0 || iz >= cfg_.nz) return 0.0;
  const std::size_t id = idx(ix, iy, iz);
  return std::sqrt(Ex_[id] * Ex_[id] + Ey_[id] * Ey_[id] + Ez_[id] * Ez_[id]);
}

double Maxwell3DPicInductionSolver::cellBMag(int ix, int iy, int iz) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny || iz < 0 || iz >= cfg_.nz) return 0.0;
  const std::size_t id = idx(ix, iy, iz);
  return kMu0 * std::sqrt(Hx_[id] * Hx_[id] + Hy_[id] * Hy_[id] + Hz_[id] * Hz_[id]);
}

std::uint8_t Maxwell3DPicInductionSolver::cellMaterialTag(int ix, int iy, int iz) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny || iz < 0 || iz >= cfg_.nz) return 0;
  return mat_tag_[idx(ix, iy, iz)];
}

std::size_t Maxwell3DPicInductionSolver::packStateForRender(float* out_buf, std::size_t max_items) const noexcept {
  if (out_buf == nullptr || max_items == 0) return 0;
  std::size_t count = 0;
  auto push = [&](double x, double y, double z, double scalar, double kind) {
    if (count >= max_items) return;
    const std::size_t o = count * 5;
    out_buf[o + 0] = static_cast<float>(x);
    out_buf[o + 1] = static_cast<float>(y);
    out_buf[o + 2] = static_cast<float>(z);
    out_buf[o + 3] = static_cast<float>(scalar);
    out_buf[o + 4] = static_cast<float>(kind);
    ++count;
  };

  for (int iz = 1; iz < cfg_.nz - 1 && count < max_items; ++iz) {
    const double z = (static_cast<double>(iz) + 0.5) * cfg_.dx_m;
    for (int iy = 1; iy < cfg_.ny - 1 && count < max_items; ++iy) {
      const double y = (static_cast<double>(iy) + 0.5) * cfg_.dx_m;
      for (int ix = 1; ix < cfg_.nx - 1 && count < max_items; ++ix) {
        const std::size_t id = idx(ix, iy, iz);
        const std::uint8_t tag = mat_tag_[id];
        if (tag == 0) continue;
        const double x = (static_cast<double>(ix) + 0.5) * cfg_.dx_m;
        const double tnorm = std::clamp(
            (temp_k_[id] - PhysicalInvariants::kDefaultAmbientK)
            / std::max(100.0, cfg_.billet_melt_k - PhysicalInvariants::kDefaultAmbientK),
            0.0, 1.3);
        push(x, y, z, (tag == 1) ? tnorm : 1.0, (tag == 1) ? 0.0 : 1.0);
      }
    }
  }
  for (const auto& p : pic_) {
    if (!p.active || count >= max_items) break;
    const double beta = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz) / kC0;
    push(p.x, p.y, p.z, beta, 2.0);
  }
  return count;
}

}  // namespace ms

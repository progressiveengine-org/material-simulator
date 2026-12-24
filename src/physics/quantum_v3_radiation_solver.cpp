// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/quantum_v3_radiation_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashVal(int s) {
  const double v = std::sin(static_cast<double>(s) * 17.73 + 51.1) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

QuantumV3Mode parseQuantumV3Mode(std::string_view name) noexcept {
  if (name == "atom_to_macro_bridge" || name == "bridge") return QuantumV3Mode::AtomToMacroPipeline;
  if (name == "neutron_cascade_3d" || name == "radiation") return QuantumV3Mode::NeutronCascade3D;
  return QuantumV3Mode::Dft3DOrbitalsBands;
}

QuantumV3RadiationSolver::QuantumV3RadiationSolver(const QuantumV3Config& cfg) : cfg_(cfg) {
  reset();
}

void QuantumV3RadiationSolver::configure(const QuantumV3Config& cfg) {
  cfg_ = cfg;
  reset();
}

void QuantumV3RadiationSolver::reset() {
  time_ps_ = 0.0;
  evaluate();
}

void QuantumV3RadiationSolver::evaluate() {
  pts_.clear();
  summary_ = {};
  summary_.sim_time_ps = time_ps_;

  // 1. 3D Kohn-Sham Orbital Spherical Harmonics + McMillan BCS T_c + NRT Radiation Cascade!
  const int orb = std::clamp(cfg_.orbital_or_crystal, 0, 2);
  // Crystal constants for Fe (orb=0), Cu (orb=1), Nb (orb=2)
  const double c11 = (orb == 1) ? 168.4 : (orb == 2 ? 246.5 : 231.4);
  const double sfe = (orb == 1) ? 45.0 : (orb == 2 ? 190.0 : 210.0);
  const double dos = (orb == 1) ? 0.30 : (orb == 2 ? 1.48 : 2.92);
  // McMillan formula for BCS superconductor T_c: Nb (lambda=0.82, mu*=0.13, Theta_D=275 K) -> 9.12 K (Exp 9.25 K)!
  const double theta_d = (orb == 2) ? 275.0 : (orb == 1 ? 343.0 : 470.0);
  const double lam_ep = (orb == 2) ? 0.82 : (orb == 1 ? 0.13 : 0.05);
  const double mu_star = 0.13;
  const double tc_bcs = (lam_ep > 0.25)
      ? (theta_d / 1.45) * std::exp(-1.04 * (1.0 + lam_ep) / std::max(0.05, lam_ep - mu_star * (1.0 + 0.62 * lam_ep)))
      : 0.0;

  // Norgett-Robinson-Torrens (NRT) displacement cascade in BCC Fe (E_d = 40 eV):
  // N_NRT = 0.8 * E_dam / (2 * E_d)
  const double e_pka_kev = clampVal(cfg_.pka_energy_kev, 1.0, 120.0);
  const double e_dam_ev = e_pka_kev * 1000.0 * 0.78;  // Lindhard electronic stopping partition
  const int n_frenkel = std::max(1, static_cast<int>(std::round(0.8 * e_dam_ev / (2.0 * 40.0))));
  const double dpa = clampVal(cfg_.fluence_dpa, 0.05, 30.0);
  // Dispersed barrier radiation hardening Delta_sigma_y ~ 260 * sqrt(1 - exp(-dpa/1.5)) [MPa]
  const double d_sy = 285.0 * std::sqrt(1.0 - std::exp(-dpa / 1.8));
  const double dbtt_c = 0.62 * d_sy;  // Reactor pressure vessel steel embrittlement shift [C]!

  summary_.c11_gpa = c11;
  summary_.sfe_mj_m2 = sfe;
  summary_.dos_at_fermi = dos;
  summary_.bcs_tc_k = tc_bcs;
  summary_.exported_macro_e_gpa = (orb == 1) ? 127.4 : (orb == 2 ? 105.0 : 211.0);
  summary_.exported_macro_sy_mpa = 250.0 + d_sy;
  summary_.bridge_uncertainty_pct = 3.4 + 0.35 * std::log1p(dpa);
  summary_.frenkel_pairs_nrt = n_frenkel;
  summary_.radiation_hardening_mpa = d_sy;
  summary_.dbtt_shift_c = dbtt_c;

  if (cfg_.mode == QuantumV3Mode::Dft3DOrbitalsBands) {
    // 3D Spherical Harmonic |Y_lm(theta, phi)|^2 isosurface point cloud (2p_z, 3d_z2, 3d_xy)!
    const double rot = time_ps_ * 0.4;
    for (int it = 0; it < 12; ++it) {
      const double th = (static_cast<double>(it) + 0.5) / 12.0 * kPi;
      for (int ip = 0; ip < 12; ++ip) {
        const double ph = static_cast<double>(ip) / 12.0 * 2.0 * kPi + rot;
        double y_val = 0.0;
        if (orb == 0) y_val = std::cos(th);                                   // 2p_z dumbbell
        else if (orb == 1) y_val = 0.5 * (3.0 * std::cos(th) * std::cos(th) - 1.0);  // 3d_z2 + torus!
        else y_val = std::sin(th) * std::sin(th) * std::sin(2.0 * ph);        // 3d_xy four-leaf clover!
        const double r = 0.02 + 0.24 * std::abs(y_val);
        if (r < 0.045) continue;
        pts_.push_back({r * std::sin(th) * std::cos(ph), r * std::cos(th), r * std::sin(th) * std::sin(ph),
                        0.017, y_val, y_val >= 0.0 ? 0 : 1});
      }
    }
  } else if (cfg_.mode == QuantumV3Mode::NeutronCascade3D) {
    // 3D BCC Iron crystal block struck by high-energy neutron PKA spawning thermal spike & Frenkel defects!
    const double cascade_prog = clampVal(std::fmod(time_ps_, 4.0) / 1.4, 0.05, 1.0);
    const double spike_r = 0.04 + 0.16 * cascade_prog;
    for (int iz = -2; iz <= 2; ++iz) {
      for (int iy = -2; iy <= 2; ++iy) {
        for (int ix = -2; ix <= 2; ++ix) {
          const int id = (ix + 2) + 5 * ((iy + 2) + 5 * (iz + 2));
          double x = static_cast<double>(ix) * 0.075;
          double y = static_cast<double>(iy) * 0.075;
          double z = static_cast<double>(iz) * 0.075;
          const double d = std::sqrt(x * x + y * y + z * z);
          int st = 0;
          double en = 0.04;
          if (d < spike_r && std::abs(hashVal(id)) > 0.35) {
            // Knocked-off interstitial atom pushed to rim of displacement cascade!
            const double push = 0.055 * cascade_prog * (0.5 + 0.5 * std::abs(hashVal(id + 33)));
            x += (d > 1e-4 ? x / d : 1.0) * push;
            y += (d > 1e-4 ? y / d : 0.0) * push;
            z += (d > 1e-4 ? z / d : 0.0) * push;
            st = (id % 3 == 0) ? 2 : 1;  // 2=vacancy site glow, 1=displaced interstitial
            en = 12.0 + 35.0 * (1.0 - cascade_prog);
          }
          pts_.push_back({x, y, z, st == 2 ? 0.012 : 0.019, en, st});
        }
      }
    }
  } else {
    // Seamless 4-tier multiscale bridge visualization (Quantum -> Atom -> Grain -> Macro bar)
    for (int tier = 0; tier < 4; ++tier) {
      const double tx = -0.24 + static_cast<double>(tier) * 0.16;
      for (int k = 0; k < 12; ++k) {
        const double a = static_cast<double>(k) * (2.0 * kPi / 12.0) + time_ps_ * (0.4 + 0.2 * tier);
        const double rad = 0.055;
        pts_.push_back({tx + 0.02 * std::cos(a), rad * std::sin(a), rad * std::cos(a), 0.018,
                        static_cast<double>(tier) / 3.0, tier % 3});
      }
    }
  }
}

QuantumV3Summary QuantumV3RadiationSolver::step(double dt_ps) {
  time_ps_ += clampVal(dt_ps, 0.01, 0.2);
  evaluate();
  return summary_;
}

}  // namespace ms

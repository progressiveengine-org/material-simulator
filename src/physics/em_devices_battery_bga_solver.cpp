// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/em_devices_battery_bga_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ms {

namespace {
constexpr double kSpeedOfLight = 299792458.0;
constexpr double kElementaryCharge = 1.602176634e-19;
constexpr double kProtonMass = 1.67262192369e-27;
constexpr double kElectronMass = 9.1093837015e-31;
constexpr double kGasConstR = 8.314462618;
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

EmDeviceMode parseEmDeviceMode(std::string_view name) noexcept {
  if (name == "magnetron" || name == "MagnetronCavity") return EmDeviceMode::MagnetronCavity;
  if (name == "battery" || name == "liion" || name == "LiIonThermalRunaway") {
    return EmDeviceMode::LiIonThermalRunaway;
  }
  if (name == "bga" || name == "pcb" || name == "PcbBgaSolderFatigue") {
    return EmDeviceMode::PcbBgaSolderFatigue;
  }
  return EmDeviceMode::RelativisticCyclotron;
}

EmDevicesBatteryBgaSolver::EmDevicesBatteryBgaSolver(const EmDeviceConfig& cfg) : cfg_(cfg) {
  reset();
}

void EmDevicesBatteryBgaSolver::configure(const EmDeviceConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void EmDevicesBatteryBgaSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  trail_.clear();
  batt_.clear();
  bga_.clear();

  if (cfg_.mode == EmDeviceMode::RelativisticCyclotron) {
    // Proton cyclotron: omega_c = q * B / m_p
    charge_c_ = kElementaryCharge;
    mass_kg_ = kProtonMass;
    const double Bz = std::max(0.2, cfg_.field_b_tesla);
    rf_omega_ = (charge_c_ * Bz) / mass_kg_;
    p_pos_ = {0.0, -0.025, 0.0};
    p_u_ = {4.0e6, 0.0, 0.0};
    trail_.reserve(260);
    // Run an initial spiral burst so t=0 already shows an informative trajectory
    runRelativisticBoris(160, 1.8e-9);
  } else if (cfg_.mode == EmDeviceMode::MagnetronCavity) {
    // 8-cavity resonant microwave magnetron (electrons, r_c = 6 mm, r_a = 18 mm)
    charge_c_ = -kElementaryCharge;
    mass_kg_ = kElectronMass;
    const double r_c = 0.006;
    const double r_a = 0.018;
    const double Va = std::max(1000.0, cfg_.voltage_kv * 1000.0 * 0.12);  // Typical 4-15 kV anode
    const double denom = r_a * std::max(0.1, 1.0 - (r_c * r_c) / (r_a * r_a));
    summary_.hull_cutoff_b_tesla = std::sqrt((8.0 * kElectronMass * Va) / (kElementaryCharge)) / denom;
    rf_omega_ = 2.0 * kPi * 2.45e9;  // 2.45 GHz ISM band magnetron
    p_pos_ = {r_c + 0.001, 0.0, 0.0};
    p_u_ = {0.0, 1.5e6, 0.0};
    trail_.reserve(260);
    runRelativisticBoris(180, 3.5e-12);
  } else if (cfg_.mode == EmDeviceMode::LiIonThermalRunaway) {
    // 3D prismatic / cylindrical 18650 NMC811 cell discretization (5 x 4 x 3 nodes)
    gas_moles_ = 0.0022;
    elec_frac_ = 1.0;
    const int nx = 5, ny = 4, nz = 3;
    for (int iz = 0; iz < nz; ++iz) {
      for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
          BatteryCellNode3D n{};
          n.ix = ix;
          n.iy = iy;
          n.iz = iz;
          n.x = (static_cast<double>(ix) / (nx - 1) - 0.5) * 0.065;
          n.y = (static_cast<double>(iy) / (ny - 1) - 0.5) * 0.018;
          n.z = (static_cast<double>(iz) / (nz - 1) - 0.5) * 0.018;
          const double r_center = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
          // Slight localized hot spot at internal nail short center
          n.temperature_k = std::max(305.0, cfg_.ambient_or_abuse_k - 18.0 * (r_center / 0.035));
          n.sei_frac = 0.15;
          n.anode_frac = 0.75;
          n.cathode_conv = 0.04;
          batt_.push_back(n);
        }
      }
    }
    stepLiIonRunaway(0.5);
  } else {
    evaluateBgaSolderArray();
  }
}

void EmDevicesBatteryBgaSolver::runRelativisticBoris(int substeps, double sub_dt_s) {
  const double Bz = std::max(0.05, cfg_.field_b_tesla);
  const double q_over_m = charge_c_ / mass_kg_;
  const double c2 = kSpeedOfLight * kSpeedOfLight;
  const double rest_mev = (mass_kg_ * c2) / (1.0e6 * kElementaryCharge);

  for (int s = 0; s < substeps; ++s) {
    const double t = time_s_;
    double Ex = 0.0, Ey = 0.0, Ez = 0.0;
    if (cfg_.mode == EmDeviceMode::RelativisticCyclotron) {
      // Oscillating RF accelerating field across central Dee gap |x| < 0.018 m
      const double gap_half = 0.018;
      if (std::abs(p_pos_[0]) < gap_half) {
        const double Vrf = std::max(5.0e3, cfg_.voltage_kv * 1000.0);
        // Phase-locked synchrocyclotron RF to keep protons accelerating across relativistic mass increase
        const double u2 = p_u_[0] * p_u_[0] + p_u_[1] * p_u_[1] + p_u_[2] * p_u_[2];
        const double gamma = std::sqrt(1.0 + u2 / c2);
        const double phase_dir = (p_u_[0] >= 0.0) ? 1.0 : -1.0;
        const double rf_mod = 0.65 + 0.35 * std::abs(std::cos(rf_omega_ * t / gamma));
        Ex = phase_dir * (Vrf / (2.0 * gap_half)) * rf_mod;
      }
      // Weak axial magnetic focusing restoring force
      Ez = -2.5e5 * p_pos_[2];
    } else {
      // Magnetron radial DC anode field + 8-cavity pi-mode azimuthal RF field
      const double r_c = 0.006;
      const double r_a = 0.018;
      const double r = std::max(r_c, std::sqrt(p_pos_[0] * p_pos_[0] + p_pos_[1] * p_pos_[1]));
      const double theta = std::atan2(p_pos_[1], p_pos_[0]);
      const double Va = std::max(1000.0, cfg_.voltage_kv * 1000.0 * 0.12);
      const double E_rad = -Va / (r * std::log(r_a / r_c));  // Points inward (anode positive, pulls e- outward)
      const double rf_amp = 0.22 * std::abs(E_rad) * std::pow(r / r_a, 3.0);
      const double E_theta = rf_amp * std::sin(4.0 * theta - rf_omega_ * t);
      Ex = E_rad * std::cos(theta) - E_theta * std::sin(theta);
      Ey = E_rad * std::sin(theta) + E_theta * std::cos(theta);
    }

    // Relativistic Boris algorithm (Birdsall & Langdon / Vay):
    // 1) Half electric acceleration: u^- = u^n + (q dt / 2m) E
    const double half_qm_dt = 0.5 * q_over_m * sub_dt_s;
    double umx = p_u_[0] + half_qm_dt * Ex;
    double umy = p_u_[1] + half_qm_dt * Ey;
    double umz = p_u_[2] + half_qm_dt * Ez;

    // 2) Relativistic Lorentz factor at midpoint
    const double um2 = umx * umx + umy * umy + umz * umz;
    const double gamma = std::sqrt(1.0 + um2 / c2);

    // 3) Magnetic rotation vector t = (q dt / (2 gamma m)) B
    const double tz = (half_qm_dt / gamma) * Bz;
    const double sz = (2.0 * tz) / (1.0 + tz * tz);
    // u' = u^- + u^- x t
    const double upx = umx + umy * tz;
    const double upy = umy - umx * tz;
    const double upz = umz;
    // u^+ = u^- + u' x s
    const double uplx = umx + upy * sz;
    const double uply = umy - upx * sz;
    const double uplz = upz;

    // 4) Second half electric acceleration
    p_u_[0] = uplx + half_qm_dt * Ex;
    p_u_[1] = uply + half_qm_dt * Ey;
    p_u_[2] = uplz + half_qm_dt * Ez;

    const double u2_new = p_u_[0] * p_u_[0] + p_u_[1] * p_u_[1] + p_u_[2] * p_u_[2];
    const double gamma_new = std::sqrt(1.0 + u2_new / c2);

    // 5) Leapfrog position push: x^{n+1} = x^n + (u^{n+1} / gamma) dt
    p_pos_[0] += (p_u_[0] / gamma_new) * sub_dt_s;
    p_pos_[1] += (p_u_[1] / gamma_new) * sub_dt_s;
    p_pos_[2] += (p_u_[2] / gamma_new) * sub_dt_s;
    time_s_ += sub_dt_s;

    const double r_now = std::sqrt(p_pos_[0] * p_pos_[0] + p_pos_[1] * p_pos_[1]);
    // Keep particle inside vacuum chamber extraction boundary
    if (cfg_.mode == EmDeviceMode::RelativisticCyclotron && r_now > 0.45) {
      p_pos_ = {0.0, -0.025, 0.0};
      p_u_ = {4.0e6, 0.0, 0.0};
    } else if (cfg_.mode == EmDeviceMode::MagnetronCavity && (r_now > 0.0178 || r_now < 0.0058)) {
      const double ang = std::atan2(p_pos_[1], p_pos_[0]) + 0.55;
      p_pos_ = {0.0068 * std::cos(ang), 0.0068 * std::sin(ang), 0.0};
      p_u_ = {-1.8e6 * std::sin(ang), 1.8e6 * std::cos(ang), 0.0};
    }

    if ((s % 2) == 0) {
      ChargedParticleTrail3D pt{};
      pt.x = p_pos_[0];
      pt.y = p_pos_[1];
      pt.z = p_pos_[2];
      pt.gamma = gamma_new;
      pt.speed_c = std::sqrt(std::max(0.0, 1.0 - 1.0 / (gamma_new * gamma_new)));
      pt.energy_mev = (gamma_new - 1.0) * rest_mev;
      if (trail_.size() >= 240) {
        trail_.erase(trail_.begin());
      }
      trail_.push_back(pt);
    }

    summary_.peak_gamma = std::max(summary_.peak_gamma, gamma_new);
    summary_.final_energy_mev = (gamma_new - 1.0) * rest_mev;
    summary_.orbit_radius_m = r_now;
  }

  summary_.sim_time_s = time_s_;
  if (cfg_.mode == EmDeviceMode::MagnetronCavity) {
    summary_.magnetron_oscillating = (Bz >= 0.85 * summary_.hull_cutoff_b_tesla);
  }
}

void EmDevicesBatteryBgaSolver::stepLiIonRunaway(double dt_s) {
  // Hatchard / Kim NREL 4-stage Arrhenius Li-ion NMC811 thermal abuse parameters
  constexpr double kRhoCp = 2580.0 * 960.0;  // J/(m^3 * K)
  constexpr double kCellVol = 0.065 * 0.018 * 0.018;  // ~2.1e-5 m^3 (~18650 scale)
  const double node_vol = kCellVol / std::max<std::size_t>(1, batt_.size());

  // Reaction enthalpy densities (W_i * H_i) [J/m^3] and Arrhenius kinetics
  constexpr double kH_sei = 257.0e3 * 610.0;
  constexpr double kA_sei = 1.667e15;
  constexpr double kEa_sei = 1.3508e5;

  constexpr double kH_ne = 1714.0e3 * 610.0;
  constexpr double kA_ne = 2.5e13;
  constexpr double kEa_ne = 1.3508e5;

  constexpr double kH_pe = 314.0e3 * 1221.0;
  constexpr double kA_pe = 6.667e13;
  constexpr double kEa_pe = 1.396e5;

  constexpr double kH_e = 155.0e3 * 406.0;
  constexpr double kA_e = 5.14e25;
  constexpr double kEa_e = 2.74e5;

  const int substeps = 10;
  const double sub_dt = clampVal(dt_s, 0.01, 2.0) / static_cast<double>(substeps);

  for (int sub = 0; sub < substeps; ++sub) {
    double total_power_w = 0.0;
    double core_t = 0.0;
    double max_dTdt = 0.0;
    double avg_t = 0.0;
    for (const auto& n : batt_) avg_t += n.temperature_k;
    avg_t /= std::max<std::size_t>(1, batt_.size());

    // Internal short circuit Joule heat (if R_short < 0.5 Ohm, nail penetration active)
    const double R_short = std::max(0.012, cfg_.short_resistance_ohm);
    const double Voc = (avg_t < 750.0) ? 4.15 : 0.8;
    const double P_short_total = (R_short < 0.45) ? (Voc * Voc / R_short) * std::exp(-time_s_ / 35.0) : 0.0;

    for (auto& n : batt_) {
      const double T = clampVal(n.temperature_k, 250.0, 1450.0);
      const double invRT = 1.0 / (kGasConstR * T);

      // 1. SEI decomposition
      const double r_sei = kA_sei * std::exp(-kEa_sei * invRT) * n.sei_frac;
      const double d_sei = std::min(n.sei_frac, r_sei * sub_dt);
      n.sei_frac -= d_sei;

      // 2. Anode-electrolyte reaction
      const double r_ne = kA_ne * std::exp(-kEa_ne * invRT) * n.anode_frac * 0.25;
      const double d_ne = std::min(n.anode_frac, r_ne * sub_dt);
      n.anode_frac -= d_ne;

      // 3. Cathode autocatalytic decomposition
      const double r_pe = kA_pe * std::exp(-kEa_pe * invRT) * n.cathode_conv * (1.0 - n.cathode_conv);
      const double d_pe = std::min(1.0 - n.cathode_conv, r_pe * sub_dt);
      n.cathode_conv += d_pe;

      // 4. Electrolyte decomposition
      const double r_e = kA_e * std::exp(-kEa_e * invRT) * elec_frac_;
      const double d_e = std::min(elec_frac_, r_e * sub_dt / static_cast<double>(batt_.size()));
      elec_frac_ = std::max(0.0, elec_frac_ - d_e);

      const double q_chem = (kH_sei * d_sei + kH_ne * d_ne + kH_pe * d_pe + kH_e * d_e) / sub_dt;
      const double r_center = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
      const double short_w = (r_center < 0.018) ? (P_short_total / 8.0) : 0.0;
      // Convective cooling to ambient + internal thermal coupling to average cell T
      const double q_cool = 32.0 * (T - 298.15) * 45.0;  // W/m^3 effective surface loss
      const double q_cond = 22000.0 * (avg_t - T);
      const double dT_dt = (q_chem + short_w / node_vol + q_cond - q_cool) / kRhoCp;

      n.temperature_k = clampVal(T + dT_dt * sub_dt, 290.0, 1420.0);
      total_power_w += (q_chem * node_vol + short_w);
      core_t = std::max(core_t, n.temperature_k);
      max_dTdt = std::max(max_dTdt, dT_dt);

      // Gas generation from SEI, cathode O2 release & electrolyte vaporization
      gas_moles_ += (0.045 * d_sei + 0.14 * d_pe + 0.22 * d_e) / static_cast<double>(batt_.size());
    }

    // Ideal gas internal headspace pressure P = nRT / V_void (void ~ 12% of cell volume)
    const double V_void = 0.12 * kCellVol;
    double P_pa = (gas_moles_ * kGasConstR * core_t) / V_void;
    constexpr double kVentBurstPa = 1.25e6;  // 1.25 MPa CID/safety vent burst threshold
    if (P_pa > kVentBurstPa) {
      summary_.battery_vented = true;
      // Vent blowdown discharge
      const double discharge = 0.18 * (P_pa - 101325.0) / kVentBurstPa * sub_dt;
      gas_moles_ = std::max(0.0015, gas_moles_ * (1.0 - std::min(0.45, discharge)));
      P_pa = (gas_moles_ * kGasConstR * core_t) / V_void;
    }

    // Casing swelling driven by internal gas pressure
    for (auto& n : batt_) {
      const double pressure_excess = std::max(0.0, P_pa - 101325.0) / 1.0e6;
      const double center_w = std::max(0.0, 1.0 - std::abs(n.x) / 0.036);
      n.swelling_mm = clampVal(pressure_excess * 2.8 * center_w, 0.0, 4.5);
    }

    time_s_ += sub_dt;
    summary_.battery_core_temp_k = core_t;
    summary_.battery_peak_dT_dt = std::max(summary_.battery_peak_dT_dt, max_dTdt);
    summary_.battery_heat_power_w = total_power_w;
    summary_.battery_gas_pressure_mpa = P_pa * 1.0e-6;
    if (core_t > 475.0 || max_dTdt > 2.5) {
      summary_.battery_runaway = true;
    }
  }
  summary_.sim_time_s = time_s_;
}

void EmDevicesBatteryBgaSolver::evaluateBgaSolderArray() {
  bga_.clear();
  // 5x5 SAC305 BGA array: 1.0 mm pitch, 0.42 mm standoff height
  // Silicon/mold package effective CTE ~ 5.8 ppm/K vs FR-4 PCB CTE ~ 16.8 ppm/K
  constexpr double kCteMismatch = 11.0e-6;  // 1/K
  constexpr double kPitchMm = 1.27;
  constexpr double kStandoffMm = 0.42;
  constexpr double kSac305ShearModMpa = 17500.0;
  constexpr double kEngelmaierEpsF = 0.325;
  const double dT = clampVal(cfg_.bga_delta_t_k, 15.0, 220.0);
  const double T_mean_c = 0.5 * (cfg_.ambient_or_abuse_k - 273.15 + 25.0);
  // Engelmaier fatigue ductility exponent c = -0.442 - 6e-4 * T_mean + 1.74e-2 * ln(1 + f)
  const double c_exp = clampVal(-0.442 - 6.0e-4 * T_mean_c + 1.74e-2 * std::log(1.0 + 24.0), -0.62, -0.34);

  double max_dnp = 0.0;
  double max_shear = 0.0;
  double min_life = std::numeric_limits<double>::max();
  double max_crack = 0.0;
  int failed_cnt = 0;

  const int cycles = std::max(1, cfg_.bga_cycles_applied);
  for (int r = 0; r < 5; ++r) {
    for (int c = 0; c < 5; ++c) {
      BgaSolderBall3D b{};
      b.row = r;
      b.col = c;
      b.x_mm = (static_cast<double>(c) - 2.0) * kPitchMm;
      b.y_mm = (static_cast<double>(r) - 2.0) * kPitchMm;
      b.dnp_mm = std::sqrt(b.x_mm * b.x_mm + b.y_mm * b.y_mm);
      // Shear strain range delta_gamma = DNP * dAlpha * dT / h_standoff (corner strain concentration 1.18x)
      const double corner_boost = (b.dnp_mm > 2.8) ? 1.18 : 1.0;
      b.shear_strain = std::max(1.5e-4, corner_boost * (b.dnp_mm * kCteMismatch * dT) / kStandoffMm);
      // Darveaux viscoplastic strain energy density per cycle dW [MPa]
      b.creep_energy_mpa = 0.42 * kSac305ShearModMpa * b.shear_strain * b.shear_strain * 18.0;
      // Engelmaier-Coffin-Manson life N_f = 0.5 * (delta_gamma / (2 * eps_f'))^(1/c)
      const double ratio = std::max(1.0e-4, b.shear_strain / (2.0 * kEngelmaierEpsF));
      b.cycles_to_fail = clampVal(0.5 * std::pow(ratio, 1.0 / c_exp), 25.0, 5.0e6);
      b.crack_ratio = clampVal(static_cast<double>(cycles) / b.cycles_to_fail, 0.0, 1.0);
      b.failed = (b.crack_ratio >= 0.999);

      max_dnp = std::max(max_dnp, b.dnp_mm);
      max_shear = std::max(max_shear, b.shear_strain * 100.0);
      min_life = std::min(min_life, b.cycles_to_fail);
      max_crack = std::max(max_crack, b.crack_ratio);
      if (b.failed) ++failed_cnt;
      bga_.push_back(b);
    }
  }

  summary_.sim_time_s = static_cast<double>(cycles);
  summary_.bga_max_dnp_mm = max_dnp;
  summary_.bga_max_shear_pct = max_shear;
  summary_.bga_min_life_cycles = (min_life < 1.0e9) ? min_life : 0.0;
  summary_.bga_failed_balls = failed_cnt;
  summary_.bga_max_crack_ratio = max_crack;
}

EmDeviceSummary EmDevicesBatteryBgaSolver::step(double dt_s) {
  if (cfg_.mode == EmDeviceMode::RelativisticCyclotron) {
    runRelativisticBoris(32, 1.8e-9);
  } else if (cfg_.mode == EmDeviceMode::MagnetronCavity) {
    runRelativisticBoris(36, 3.5e-12);
  } else if (cfg_.mode == EmDeviceMode::LiIonThermalRunaway) {
    stepLiIonRunaway(dt_s);
  } else {
    cfg_.bga_cycles_applied += std::max(10, static_cast<int>(dt_s * 120.0));
    evaluateBgaSolderArray();
  }
  return summary_;
}

}  // namespace ms

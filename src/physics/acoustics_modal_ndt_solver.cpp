// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/acoustics_modal_ndt_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

AcousticsNdtMode parseAcousticsNdtMode(std::string_view name) noexcept {
  if (name == "modal" || name == "audio" || name == "ModalMaterialAudio") {
    return AcousticsNdtMode::ModalMaterialAudio;
  }
  return AcousticsNdtMode::UltrasonicPulseEchoNdt;
}

AcousticsModalNdtSolver::AcousticsModalNdtSolver(const MaterialSpec& mat, const AcousticsNdtConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  (void)evaluate();
}

void AcousticsModalNdtSolver::configure(const MaterialSpec& mat, const AcousticsNdtConfig& cfg) {
  mat_ = mat;
  cfg_ = cfg;
  (void)evaluate();
}

AcousticsNdtSummary AcousticsModalNdtSolver::evaluate() {
  modes_.clear();
  ascan_.assign(96, 0.0);
  summary_ = {};

  const double rho = std::max(100.0, mat_.density_kg_m3);
  const double E = std::max(1.0e7, mat_.youngs_modulus_pa);
  const double G = mat_.shearModulusPa();
  const double c_l = mat_.longitudinalWaveSpeedMS();
  const double c_s = std::sqrt(G / rho);

  // Material internal-friction Q-factor (glass ~ 1800, steel ~ 950, timber ~ 120, brick ~ 65)
  double q_mat = 600.0;
  if (mat_.material_class == MaterialClass::CeramicGlass) q_mat = 1650.0;
  else if (mat_.material_class == MaterialClass::MetalAlloy) q_mat = 920.0;
  else if (mat_.material_class == MaterialClass::MasonryConcrete) q_mat = 68.0;
  else if (mat_.material_class == MaterialClass::TimberWood) q_mat = 140.0;
  else if (mat_.material_class == MaterialClass::PolymerElastomer) q_mat = 24.0;

  // Free-free Euler-Bernoulli flexural beam roots beta_k * L = 4.730, 7.853, 10.996, 14.137, ...
  const double L = clampVal(cfg_.specimen_length_m, 0.05, 2.0);
  const double h = clampVal(cfg_.specimen_thick_m, 0.004, 0.25);
  const double r_gyr = h / std::sqrt(12.0);
  const double c_bar = std::sqrt(E / rho);
  constexpr double kRoots[8] = {4.73004, 7.85320, 10.9956, 14.1372, 17.2788, 20.4204, 23.5619, 26.7035};

  for (int k = 0; k < 8; ++k) {
    const double bl = kRoots[k];
    const double freq = (bl * bl / (2.0 * kPi * L * L)) * c_bar * r_gyr;
    AcousticModalMode m{};
    m.mode_index = k + 1;
    m.freq_hz = clampVal(freq, 80.0, 14500.0);
    // Rayleigh stiffness-proportional damping grows smoothly at high modes
    m.damping_zeta = clampVal((1.0 / (2.0 * q_mat)) * (1.0 + 0.18 * static_cast<double>(k)), 0.00025, 0.12);
    m.amplitude = 1.0 / (1.0 + 0.45 * static_cast<double>(k));
    modes_.push_back(m);
  }

  // Ultrasonic Pulse-Echo NDT A-scan simulation (travel time t = 2 * depth / c_L)
  const double thick_mm = h * 1000.0;
  const double flaw_d_mm = clampVal(cfg_.flaw_depth_mm, 3.0, thick_mm - 3.0);
  const double flaw_sz_mm = clampVal(cfg_.flaw_size_mm, 0.0, 25.0);
  const double t_back_us = (2.0 * h / c_l) * 1.0e6;
  const double t_flaw_us = (2.0 * (flaw_d_mm * 1.0e-3) / c_l) * 1.0e6;
  const double t_window_us = std::max(4.0, t_back_us * 1.25);
  const double freq_mhz = clampVal(cfg_.probe_freq_mhz, 0.5, 10.0);
  const double flaw_ref = clampVal((flaw_sz_mm / 8.0) * 0.85, 0.0, 0.92);

  for (std::size_t i = 0; i < ascan_.size(); ++i) {
    const double t_us = (static_cast<double>(i) / static_cast<double>(ascan_.size() - 1)) * t_window_us;
    // Initial bang / front-wall pulse at t=0
    const double w0 = 0.95 * std::exp(-((t_us - 0.5) * (t_us - 0.5)) / 0.18) * std::cos(2.0 * kPi * freq_mhz * t_us);
    // Hidden subsurface flaw echo at t_flaw_us (attenuated by material damping)
    const double atten_f = std::exp(-0.015 * flaw_d_mm);
    const double wf = flaw_ref * atten_f * std::exp(-((t_us - t_flaw_us) * (t_us - t_flaw_us)) / 0.22) *
                      std::cos(2.0 * kPi * freq_mhz * (t_us - t_flaw_us));
    // Back-wall echo at t_back_us (shadowed slightly by flaw above it!)
    const double atten_b = std::exp(-0.015 * thick_mm) * (1.0 - 0.45 * flaw_ref);
    const double wb = 0.88 * atten_b * std::exp(-((t_us - t_back_us) * (t_us - t_back_us)) / 0.24) *
                      std::cos(2.0 * kPi * freq_mhz * (t_us - t_back_us));
    const double grain_noise = 0.018 * std::sin(static_cast<double>(i) * 17.3);
    ascan_[i] = clampVal(w0 + wf + wb + grain_noise, -1.0, 1.0);
  }

  // Peak-detector time-of-flight inversion between front-wall and back-wall
  const bool detected = (flaw_sz_mm >= 1.2);
  const double detected_depth = detected ? (0.5 * c_l * (t_flaw_us * 1.0e-6) * 1000.0) : 0.0;
  const double snr_db = detected ? (20.0 * std::log10(std::max(0.02, flaw_ref) / 0.018)) : 0.0;

  summary_.longitudinal_c_m_s = c_l;
  summary_.shear_c_m_s = c_s;
  summary_.fundamental_hz = modes_.front().freq_hz;
  summary_.quality_factor_q = q_mat;
  summary_.detected_flaw_depth_mm = detected_depth;
  summary_.backwall_echo_us = t_back_us;
  summary_.flaw_echo_us = detected ? t_flaw_us : 0.0;
  summary_.flaw_snr_db = snr_db;
  summary_.flaw_detected = detected;
  return summary_;
}

std::string AcousticsModalNdtSolver::modalSpectrumJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(4);
  os << "{\"q\":" << summary_.quality_factor_q << ",\"modes\":[";
  for (std::size_t i = 0; i < modes_.size(); ++i) {
    if (i > 0) os << ",";
    os << "{\"f\":" << modes_[i].freq_hz
       << ",\"z\":" << modes_[i].damping_zeta
       << ",\"a\":" << modes_[i].amplitude << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms

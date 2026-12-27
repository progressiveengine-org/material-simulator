#include "physics/soap_film_optics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Wyman et al. (2013) analytic multi-lobe Gaussian approximation to CIE 1931 2-deg color matching functions
inline void cie1931XYZ(double lam_nm, double& X, double& Y, double& Z) {
  const double t1 = (lam_nm - 442.0) * ((lam_nm < 442.0) ? 0.0624 : 0.0374);
  const double t2 = (lam_nm - 599.8) * ((lam_nm < 599.8) ? 0.0264 : 0.0323);
  const double t3 = (lam_nm - 501.1) * ((lam_nm < 501.1) ? 0.0490 : 0.0382);
  X = 0.362 * std::exp(-0.5 * t1 * t1) + 1.056 * std::exp(-0.5 * t2 * t2) - 0.065 * std::exp(-0.5 * t3 * t3);

  const double u1 = (lam_nm - 568.8) * ((lam_nm < 568.8) ? 0.0213 : 0.0247);
  const double u2 = (lam_nm - 530.9) * ((lam_nm < 530.9) ? 0.0613 : 0.0322);
  Y = 0.821 * std::exp(-0.5 * u1 * u1) + 0.286 * std::exp(-0.5 * u2 * u2);

  const double v1 = (lam_nm - 437.0) * ((lam_nm < 437.0) ? 0.0845 : 0.0278);
  const double v2 = (lam_nm - 459.0) * ((lam_nm < 459.0) ? 0.0385 : 0.0725);
  Z = 1.217 * std::exp(-0.5 * v1 * v1) + 0.681 * std::exp(-0.5 * v2 * v2);
}

inline double nextRand01(uint32_t& st) {
  st ^= st << 13;
  st ^= st >> 17;
  st ^= st << 5;
  return static_cast<double>(st & 0x00FFFFFFu) / static_cast<double>(0x01000000u);
}

}  // namespace

std::array<float, 3> evalAiryFresnelSoapRGB(double thickness_nm, double cos_theta_i, double n_film) {
  const double ci = std::clamp(cos_theta_i, 0.03, 1.0);
  const double si = std::sqrt(std::max(0.0, 1.0 - ci * ci));
  const double st = si / std::max(n_film, 1.05);
  const double ct = std::sqrt(std::max(1.0e-6, 1.0 - st * st));

  const double rs = (ci - n_film * ct) / (ci + n_film * ct);
  const double rp = (n_film * ci - ct) / (n_film * ci + ct);
  const double Rs = rs * rs;
  const double Rp = rp * rp;

  const double d_nm = std::max(0.0, thickness_nm);
  double X = 0.0, Y = 0.0, Z = 0.0;
  double Yw = 0.0;
  for (int lam = 380; lam <= 780; lam += 10) {
    double cx, cy, cz;
    cie1931XYZ(static_cast<double>(lam), cx, cy, cz);
    Yw += cy;
    // Exact Airy multiple-beam interference with pi phase shift at air->film front boundary -> sin^2(delta/2)
    const double delta = (4.0 * kPi * n_film * d_nm * ct) / static_cast<double>(lam);
    const double s2 = std::sin(0.5 * delta);
    const double s2q = s2 * s2;
    const double R_s = (4.0 * Rs * s2q) / ((1.0 - Rs) * (1.0 - Rs) + 4.0 * Rs * s2q);
    const double R_p = (4.0 * Rp * s2q) / ((1.0 - Rp) * (1.0 - Rp) + 4.0 * Rp * s2q);
    const double R = 0.5 * (R_s + R_p);
    X += R * cx;
    Y += R * cy;
    Z += R * cz;
  }
  const double invYw = 1.0 / std::max(Yw, 1.0e-6);
  X *= invYw; Y *= invYw; Z *= invYw;

  // CIE XYZ -> linear sRGB
  const double r = std::max(0.0, 3.2406 * X - 1.5372 * Y - 0.4986 * Z);
  const double g = std::max(0.0, -0.9689 * X + 1.8758 * Y + 0.0415 * Z);
  const double b = std::max(0.0, 0.0557 * X - 0.2040 * Y + 1.0570 * Z);
  return {static_cast<float>(r), static_cast<float>(g), static_cast<float>(b)};
}

double evalTaylorCulickSpeed(double surface_tension_n_m, double thickness_nm, double rho) {
  const double h_m = std::max(thickness_nm * 1.0e-9, 1.0e-8);
  return std::sqrt((2.0 * std::max(surface_tension_n_m, 1.0e-4)) / (std::max(rho, 1.0) * h_m));
}

double evalPlateauSeptumRadius(double r1_m, double r2_m) {
  const double diff = std::abs(1.0 / std::max(r2_m, 1.0e-4) - 1.0 / std::max(r1_m, 1.0e-4));
  return (diff < 1.0e-5) ? 1.0e5 : (1.0 / diff);
}

SoapFilmScenario parseSoapFilmScenario(const std::string& name) {
  if (name == "double_bubble_plateau" || name == "double_bubble") return SoapFilmScenario::DoubleBubblePlateau;
  if (name == "culick_rim_burst" || name == "burst") return SoapFilmScenario::CulickRimBurst;
  if (name == "wire_frame_catenoid" || name == "catenoid") return SoapFilmScenario::WireFrameCatenoid;
  return SoapFilmScenario::GiantSoapBubble;
}

std::string soapFilmScenarioName(SoapFilmScenario s) {
  switch (s) {
    case SoapFilmScenario::DoubleBubblePlateau: return "double_bubble_plateau";
    case SoapFilmScenario::CulickRimBurst:      return "culick_rim_burst";
    case SoapFilmScenario::WireFrameCatenoid:   return "wire_frame_catenoid";
    case SoapFilmScenario::GiantSoapBubble:
    default:                                    return "giant_soap_bubble";
  }
}

SoapFilmOptics3DSolver::SoapFilmOptics3DSolver(const SoapFilmConfig& cfg) {
  reset(cfg);
}

void SoapFilmOptics3DSolver::reset(const SoapFilmConfig& cfg) {
  cfg_ = cfg;
  cfg_.film_thickness_nm = std::clamp(cfg_.film_thickness_nm, 100.0, 1150.0);
  cfg_.surface_tension_mn = std::clamp(cfg_.surface_tension_mn, 15.0, 75.0);
  cfg_.refractive_index = std::clamp(cfg_.refractive_index, 1.25, 1.55);
  cfg_.drainage_rate = std::clamp(cfg_.drainage_rate, 0.05, 3.5);
  cfg_.radius_ratio = std::clamp(cfg_.radius_ratio, 0.45, 0.98);
  cfg_.slowmo_scale = std::clamp(cfg_.slowmo_scale, 0.003, 0.06);

  summary_ = SoapFilmSummary{};
  const std::size_t N = static_cast<std::size_t>(kGridW * kGridH);
  h_nm_.assign(N, static_cast<float>(cfg_.film_thickness_nm));
  h_next_.assign(N, static_cast<float>(cfg_.film_thickness_nm));
  vort_.assign(N, 0.0f);
  film_rgba_.assign(N * 4, 0.0f);
  airy_lut_rgba_.assign(static_cast<std::size_t>(kLutW * kLutH * 4), 0.0f);
  droplets_.assign(kMaxDroplets, BurstMistDroplet{});
  burst_time_s_ = 0.0;
  hole_theta_rad_ = 0.0;
  rng_state_ = 20261227u;

  rebuildAiryFresnelLut();
  initThicknessField();

  if (cfg_.scenario == SoapFilmScenario::CulickRimBurst) {
    summary_.burst_active = true;
    // Start mid-burst (~52 deg opening) so the retracting beaded Taylor-Culick rim & spray are immediately dramatic!
    stepCulickBurst(0.012 / std::max(cfg_.slowmo_scale, 0.004));
  }
  rebuildFieldTextureAndSummary();
}

void SoapFilmOptics3DSolver::updateLiveControls(const SoapFilmConfig& cfg) {
  const bool scen_changed = (cfg.scenario != cfg_.scenario);
  const bool n_changed = (std::abs(cfg.refractive_index - cfg_.refractive_index) > 0.005);
  const bool h_changed = (std::abs(cfg.film_thickness_nm - cfg_.film_thickness_nm) > 12.0);
  const bool rr_changed = (std::abs(cfg.radius_ratio - cfg_.radius_ratio) > 0.02);

  cfg_.surface_tension_mn = std::clamp(cfg.surface_tension_mn, 15.0, 75.0);
  cfg_.drainage_rate = std::clamp(cfg.drainage_rate, 0.05, 3.5);
  cfg_.slowmo_scale = std::clamp(cfg.slowmo_scale, 0.003, 0.06);
  cfg_.radius_ratio = std::clamp(cfg.radius_ratio, 0.45, 0.98);

  if (scen_changed || rr_changed) {
    reset(cfg);
    return;
  }
  if (n_changed) {
    cfg_.refractive_index = std::clamp(cfg.refractive_index, 1.25, 1.55);
    rebuildAiryFresnelLut();
  }
  if (h_changed) {
    const double ratio = std::clamp(cfg.film_thickness_nm, 100.0, 1150.0) / std::max(cfg_.film_thickness_nm, 50.0);
    cfg_.film_thickness_nm = std::clamp(cfg.film_thickness_nm, 100.0, 1150.0);
    for (float& h : h_nm_) h = std::clamp(static_cast<float>(h * ratio), 14.0f, 1380.0f);
  }
  rebuildFieldTextureAndSummary();
}

void SoapFilmOptics3DSolver::triggerPunctureBurst() {
  summary_.burst_active = true;
  burst_time_s_ = 0.0;
  hole_theta_rad_ = 0.04;
  for (auto& d : droplets_) d.active = false;
}

void SoapFilmOptics3DSolver::step(double dt) {
  if (dt <= 0.0) return;
  const double cdt = std::min(dt, 0.04);
  summary_.sim_time_s += cdt;

  stepMarangoniDrainage(cdt);
  if (summary_.burst_active || cfg_.scenario == SoapFilmScenario::CulickRimBurst) {
    summary_.burst_active = true;
    stepCulickBurst(cdt);
  }
  rebuildFieldTextureAndSummary();
}

void SoapFilmOptics3DSolver::rebuildAiryFresnelLut() {
  for (int j = 0; j < kLutH; ++j) {
    const double ci = 0.05 + 0.95 * (static_cast<double>(j) / static_cast<double>(kLutH - 1));
    for (int i = 0; i < kLutW; ++i) {
      const double d_nm = 1400.0 * (static_cast<double>(i) / static_cast<double>(kLutW - 1));
      const auto rgb = evalAiryFresnelSoapRGB(d_nm, ci, cfg_.refractive_index);
      const std::size_t off = static_cast<std::size_t>(j * kLutW + i) * 4u;
      airy_lut_rgba_[off + 0] = rgb[0];
      airy_lut_rgba_[off + 1] = rgb[1];
      airy_lut_rgba_[off + 2] = rgb[2];
      airy_lut_rgba_[off + 3] = 0.2126f * rgb[0] + 0.7152f * rgb[1] + 0.0722f * rgb[2];
    }
  }
}

void SoapFilmOptics3DSolver::initThicknessField() {
  // Initialize realistic gravity-stratified film thickness + rich Marangoni surfactant swirl islands (ref_soap_film.jpg!)
  const double h0 = cfg_.film_thickness_nm;
  for (int j = 0; j < kGridH; ++j) {
    // v = 0 bottom pooling lip (thick), v = 1 top apex (thin -> Newton Black Film!)
    const double v = static_cast<double>(j) / static_cast<double>(kGridH - 1);
    for (int i = 0; i < kGridW; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(kGridW - 1);
      const double phi = 2.0 * kPi * u;
      // Gravity drainage gradient: thick bottom (~1.65*h0) -> crisp Newton bands -> thin top (~0.18*h0)
      double h = h0 * (1.72 - 1.54 * std::pow(v, 0.88));
      // Multi-scale rising Marangoni thermal/surfactant vortex plumes (periodic in u!)
      const double swirl =
          std::sin(2.0 * phi + 4.8 * v) * 0.24 +
          std::cos(3.0 * phi - 7.5 * v + 1.2 * std::sin(phi)) * 0.16 +
          std::sin(5.0 * phi + 11.0 * v) * 0.08;
      h += h0 * swirl * std::sin(kPi * v);

      // For WireFrameCatenoid: create distinct quantized surfactant stratification terraces & Newton Black patch at top!
      if (cfg_.scenario == SoapFilmScenario::WireFrameCatenoid) {
        if (v > 0.76) {
          h = std::min(h, 24.0 + 48.0 * std::max(0.0, 0.88 - v) / 0.12);
        }
        // Subtle 22 nm surfactant bilayer terrace quantization like ref_soap_film.jpg!
        const double q = std::round(h / 26.0) * 26.0;
        h = 0.70 * h + 0.30 * q;
      }

      const int idx = j * kGridW + i;
      h_nm_[idx] = static_cast<float>(std::clamp(h, 16.0, 1360.0));
      vort_[idx] = static_cast<float>(swirl);
    }
  }
}

void SoapFilmOptics3DSolver::stepMarangoniDrainage(double dt) {
  const double rate = cfg_.drainage_rate;
  const double t = summary_.sim_time_s;
  const float drain_k = static_cast<float>(0.028 * rate * dt);
  const float adv_s = static_cast<float>(0.24 * rate * dt);

  for (int j = 0; j < kGridH; ++j) {
    const double v = static_cast<double>(j) / static_cast<double>(kGridH - 1);
    for (int i = 0; i < kGridW; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(kGridW - 1);
      const double phi = 2.0 * kPi * u;
      // Divergence-free Marangoni buoyant plume velocity field (rising lighter thin patches + swirling eddies!)
      const double psi_u = 0.18 * std::sin(2.0 * phi - t * 0.85 * rate) * std::sin(kPi * v) +
                           0.11 * std::cos(4.0 * phi + 5.0 * v + t * 1.3 * rate) * std::sin(kPi * v);
      const double psi_v = 0.14 * std::cos(2.0 * phi + 3.0 * v - t * 0.75 * rate) * std::sin(kPi * v) -
                           0.055 * (1.0 - 0.6 * v);  // Gentle downward gravity Poiseuille drainage!

      // Semi-Lagrangian bilinear backtrace (unconditionally stable & smooth swirling Newton bands!)
      double src_u = u - psi_u * adv_s;
      src_u = src_u - std::floor(src_u);
      double src_v = std::clamp(v - psi_v * adv_s, 0.0, 1.0);

      const double gx = src_u * static_cast<double>(kGridW - 1);
      const double gy = src_v * static_cast<double>(kGridH - 1);
      const int i0 = static_cast<int>(gx);
      const int j0 = std::min(kGridH - 2, static_cast<int>(gy));
      const int i1 = (i0 + 1) % kGridW;
      const int j1 = j0 + 1;
      const float fx = static_cast<float>(gx - i0);
      const float fy = static_cast<float>(gy - j0);

      const float h00 = h_nm_[j0 * kGridW + i0];
      const float h10 = h_nm_[j0 * kGridW + i1];
      const float h01 = h_nm_[j1 * kGridW + i0];
      const float h11 = h_nm_[j1 * kGridW + i1];
      float h = (h00 * (1.0f - fx) + h10 * fx) * (1.0f - fy) + (h01 * (1.0f - fx) + h11 * fx) * fy;

      // Gravity Poiseuille thinning at top apex (nucleates Newton Black Film < 35 nm!) & pooling at bottom
      const float top_thin = static_cast<float>(std::max(0.0, v - 0.62)) * drain_k * 165.0f;
      const float bot_pool = static_cast<float>(std::max(0.0, 0.22 - v)) * drain_k * 120.0f;
      h = std::clamp(h - top_thin + bot_pool, 14.0f, 1380.0f);

      const int idx = j * kGridW + i;
      h_next_[idx] = h;
      vort_[idx] = static_cast<float>(psi_u * 3.5);
    }
  }
  h_nm_.swap(h_next_);
}

void SoapFilmOptics3DSolver::stepCulickBurst(double dt) {
  // Real Taylor-Culick rim retraction speed v_c = sqrt(2*sigma / (rho*h))!
  const double sigma_si = cfg_.surface_tension_mn * 1.0e-3;
  const double v_culick = evalTaylorCulickSpeed(sigma_si, cfg_.film_thickness_nm, 1000.0);
  const double R_bubble = 0.34;
  const double dt_phys = dt * cfg_.slowmo_scale;
  burst_time_s_ += dt_phys;

  // Opening polar angle grows at d(theta)/dt = v_culick / R_bubble!
  hole_theta_rad_ += (v_culick / R_bubble) * dt_phys;

  // Spawn glistening beaded micro-mist droplets tangentially off the retracting Taylor-Culick rim!
  if (hole_theta_rad_ > 0.08 && hole_theta_rad_ < kPi - 0.08) {
    const double s_th = std::sin(hole_theta_rad_);
    const double c_th = std::cos(hole_theta_rad_);
    int spawned = 0;
    for (auto& d : droplets_) {
      if (d.active) continue;
      if (spawned >= 6) break;
      const double phi = 2.0 * kPi * nextRand01(rng_state_);
      // Rim point on bubble centered at (0, 0.44, 0)
      const double rx = R_bubble * s_th * std::cos(phi);
      const double ry = R_bubble * c_th;
      const double rz = R_bubble * s_th * std::sin(phi);
      // Tangential + outward centrifugal mist ejection from unstable Rayleigh-Plateau rim!
      const double out_v = (0.35 + 0.55 * nextRand01(rng_state_)) * (v_culick * cfg_.slowmo_scale * 1.8);
      d.pos = {static_cast<float>(rx), static_cast<float>(0.44 + ry), static_cast<float>(rz)};
      d.vel = {
          static_cast<float>((std::cos(phi) * (c_th * 0.5 + 0.85) + (nextRand01(rng_state_) - 0.5) * 0.25) * out_v),
          static_cast<float>((-s_th * 0.65 + (nextRand01(rng_state_) - 0.5) * 0.3) * out_v),
          static_cast<float>((std::sin(phi) * (c_th * 0.5 + 0.85) + (nextRand01(rng_state_) - 0.5) * 0.25) * out_v),
      };
      d.radius = static_cast<float>(0.0025 + 0.0042 * nextRand01(rng_state_));
      d.age = 0.0f;
      d.active = true;
      spawned++;
    }
  }

  for (auto& d : droplets_) {
    if (!d.active) continue;
    d.age += static_cast<float>(dt);
    d.vel[1] -= static_cast<float>(0.38 * dt);  // Gentle slow-mo gravity
    d.pos[0] += d.vel[0] * static_cast<float>(dt);
    d.pos[1] += d.vel[1] * static_cast<float>(dt);
    d.pos[2] += d.vel[2] * static_cast<float>(dt);
    if (d.age > 2.4f || d.pos[1] < 0.02f) d.active = false;
  }

  // Auto-reinflate fresh bubble smoothly after complete shatter in CulickRimBurst showcase!
  if (hole_theta_rad_ > kPi + 0.55) {
    if (cfg_.scenario == SoapFilmScenario::CulickRimBurst) {
      hole_theta_rad_ = 0.06;
      burst_time_s_ = 0.0;
      initThicknessField();
      for (auto& d : droplets_) d.active = false;
    } else {
      summary_.burst_active = false;
      hole_theta_rad_ = 0.0;
    }
  }
}

void SoapFilmOptics3DSolver::rebuildFieldTextureAndSummary() {
  double h_min = 1e9, h_max = 0.0, h_sum = 0.0;
  int n_black = 0;
  bool finite = true;
  const int N = kGridW * kGridH;

  for (int idx = 0; idx < N; ++idx) {
    const float h = h_nm_[idx];
    if (!std::isfinite(h)) finite = false;
    h_min = std::min(h_min, static_cast<double>(h));
    h_max = std::max(h_max, static_cast<double>(h));
    h_sum += static_cast<double>(h);
    if (h < 45.0f) n_black++;

    const std::size_t off = static_cast<std::size_t>(idx) * 4u;
    film_rgba_[off + 0] = std::clamp(h / 1400.0f, 0.0f, 1.0f);
    film_rgba_[off + 1] = vort_[idx];
    // Quantized lipid/surfactant terrace highlight for macro realism
    film_rgba_[off + 2] = std::sin(h * 0.14f) * 0.5f + 0.5f;
    film_rgba_[off + 3] = 1.0f;
  }

  const double sigma_si = cfg_.surface_tension_mn * 1.0e-3;
  const double r1 = 0.27;
  const double r2 = r1 * cfg_.radius_ratio;
  summary_.min_thickness_nm = h_min;
  summary_.max_thickness_nm = h_max;
  summary_.mean_thickness_nm = h_sum / static_cast<double>(N);
  summary_.culick_speed_ms = evalTaylorCulickSpeed(sigma_si, summary_.mean_thickness_nm, 1000.0);
  summary_.hole_angle_deg = std::clamp(hole_theta_rad_ * (180.0 / kPi), 0.0, 180.0);
  // Young-Laplace excess pressure inside double-sided soap bubble: Delta P = 4 * sigma / R (2 interfaces!)
  summary_.laplace_dp1_pa = (4.0 * sigma_si) / r1;
  summary_.laplace_dp2_pa = (4.0 * sigma_si) / r2;
  summary_.septum_radius_m = evalPlateauSeptumRadius(r1, r2);
  summary_.plateau_angle_deg = 120.0;
  // Rayleigh quadrupole oscillation frequency f_2 = (1 / 2pi) * sqrt(8*sigma / (rho_eff * R^3))
  const double rho_air = 1.225;
  summary_.rayleigh_freq_hz = (1.0 / (2.0 * kPi)) * std::sqrt((8.0 * sigma_si) / (rho_air * std::pow(0.06, 3.0)));
  summary_.newton_black_pct = 100.0 * static_cast<double>(n_black) / static_cast<double>(N);
  summary_.all_finite = finite;
}

std::string SoapFilmOptics3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << soapFilmScenarioName(cfg_.scenario) << "\","
     << "\"min_h_nm\":" << summary_.min_thickness_nm << ","
     << "\"mean_h_nm\":" << summary_.mean_thickness_nm << ","
     << "\"max_h_nm\":" << summary_.max_thickness_nm << ","
     << "\"sigma_mn\":" << cfg_.surface_tension_mn << ","
     << "\"n_film\":" << cfg_.refractive_index << ","
     << "\"culick_ms\":" << summary_.culick_speed_ms << ","
     << "\"hole_deg\":" << summary_.hole_angle_deg << ","
     << "\"dp1_pa\":" << summary_.laplace_dp1_pa << ","
     << "\"dp2_pa\":" << summary_.laplace_dp2_pa << ","
     << "\"septum_m\":" << summary_.septum_radius_m << ","
     << "\"plateau_deg\":" << summary_.plateau_angle_deg << ","
     << "\"nbf_pct\":" << summary_.newton_black_pct << ","
     << "\"burst\":" << (summary_.burst_active ? "true" : "false") << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string SoapFilmOptics3DSolver::spectrumPlotJson() const {
  // Emit 41-point reflectance spectrum R(lambda) for lambda in [380..780 nm] at mean thickness + normal incidence!
  const double d_nm = summary_.mean_thickness_nm;
  const double n = cfg_.refractive_index;
  const double r0 = (1.0 - n) / (1.0 + n);
  const double R1 = r0 * r0;
  std::ostringstream os;
  os << std::fixed << std::setprecision(4);
  os << "{\"h_nm\":" << d_nm << ",\"n\":" << n << ",\"spec\":[";
  bool first = true;
  for (int lam = 380; lam <= 780; lam += 10) {
    const double delta = (4.0 * kPi * n * d_nm) / static_cast<double>(lam);
    const double s2 = std::sin(0.5 * delta);
    const double R = (4.0 * R1 * s2 * s2) / ((1.0 - R1) * (1.0 - R1) + 4.0 * R1 * s2 * s2);
    if (!first) os << ",";
    first = false;
    os << "[" << lam << "," << (R * 100.0) << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms

#include "physics/black_hole_gr_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

double evalKerrHorizonOverRs(double spin_a) {
  const double a = std::clamp(spin_a, 0.0, 0.9999);
  return 0.5 * (1.0 + std::sqrt(std::max(0.0, 1.0 - a * a)));
}

double evalKerrIscoOverRs(double spin_a) {
  // Bardeen-Press-Teukolsky (1972) exact prograde Kerr ISCO (in units of M = r_s/2, then /2 -> r_s)
  const double a = std::clamp(spin_a, 0.0, 0.9999);
  const double z1 = 1.0 + std::cbrt(1.0 - a * a) * (std::cbrt(1.0 + a) + std::cbrt(1.0 - a));
  const double z2 = std::sqrt(3.0 * a * a + z1 * z1);
  const double r_isco_M = 3.0 + z2 - std::sqrt(std::max(0.0, (3.0 - z1) * (3.0 + z1 + 2.0 * z2)));
  return 0.5 * r_isco_M;
}

double evalKerrProgradePhotonOrbitOverRs(double spin_a) {
  const double a = std::clamp(spin_a, 0.0, 0.9999);
  const double r_ph_M = 2.0 * (1.0 + std::cos((2.0 / 3.0) * std::acos(-a)));
  return 0.5 * r_ph_M;
}

double evalEinsteinWeakDeflectionDeg(double impact_b_rs) {
  // alpha = 4GM / (c^2 b) = 2 * r_s / b (radians)
  return (2.0 / std::max(impact_b_rs, 0.5)) * (180.0 / kPi);
}

double evalNovikovThorneTempNorm(double r_rs, double r_isco_rs) {
  if (r_rs <= r_isco_rs) return 0.0;
  // Normalized Shakura-Sunyaev / Novikov-Thorne radial effective temperature profile (peaks near 1.36 * r_isco!)
  const double x = r_rs / std::max(r_isco_rs, 0.5);
  const double raw = std::pow(x, -0.75) * std::pow(std::max(0.0, 1.0 - std::sqrt(1.0 / x)), 0.25);
  // Peak occurs at x = (7/6)^2 = 1.3611 -> raw_max = 0.4883
  return std::clamp(raw / 0.4883, 0.0, 1.0);
}

BlackHoleScenario parseBlackHoleScenario(const std::string& name) {
  if (name == "eht_m87_230ghz" || name == "eht_m87") return BlackHoleScenario::EhtM87Radio;
  if (name == "schwarzschild_einstein" || name == "einstein_ring") return BlackHoleScenario::SchwarzschildEinstein;
  if (name == "quasar_relativistic_jet" || name == "quasar_jet") return BlackHoleScenario::QuasarBlandfordZnajek;
  return BlackHoleScenario::GargantuaKerr;
}

std::string blackHoleScenarioName(BlackHoleScenario s) {
  switch (s) {
    case BlackHoleScenario::EhtM87Radio:           return "eht_m87_230ghz";
    case BlackHoleScenario::SchwarzschildEinstein: return "schwarzschild_einstein";
    case BlackHoleScenario::QuasarBlandfordZnajek: return "quasar_relativistic_jet";
    case BlackHoleScenario::GargantuaKerr:
    default:                                       return "gargantua_kerr";
  }
}

BlackHoleGR3DSolver::BlackHoleGR3DSolver(const BlackHoleGRConfig& cfg) {
  reset(cfg);
}

void BlackHoleGR3DSolver::reset(const BlackHoleGRConfig& cfg) {
  cfg_ = cfg;
  cfg_.spin_a = std::clamp(cfg_.spin_a, 0.0, 0.998);
  cfg_.mass_solar = std::clamp(cfg_.mass_solar, 3.0, 6.6e10);
  cfg_.inclination_deg = std::clamp(cfg_.inclination_deg, 4.0, 88.0);
  cfg_.disk_outer_rs = std::clamp(cfg_.disk_outer_rs, 4.5, 16.0);
  cfg_.doppler_strength = std::clamp(cfg_.doppler_strength, 0.0, 1.4);
  summary_ = BlackHoleGRSummary{};
  recomputeRelativisticMetricsAndRays();
}

void BlackHoleGR3DSolver::updateLiveControls(const BlackHoleGRConfig& cfg) {
  cfg_.scenario = cfg.scenario;
  cfg_.spin_a = std::clamp(cfg.spin_a, 0.0, 0.998);
  cfg_.mass_solar = std::clamp(cfg.mass_solar, 3.0, 6.6e10);
  cfg_.inclination_deg = std::clamp(cfg.inclination_deg, 4.0, 88.0);
  cfg_.disk_outer_rs = std::clamp(cfg.disk_outer_rs, 4.5, 16.0);
  cfg_.doppler_strength = std::clamp(cfg.doppler_strength, 0.0, 1.4);
  cfg_.show_geodesics = cfg.show_geodesics;
  cfg_.eht_230ghz_filter = cfg.eht_230ghz_filter;
  recomputeRelativisticMetricsAndRays();
}

void BlackHoleGR3DSolver::step(double dt) {
  if (dt <= 0.0) return;
  summary_.sim_time_s += std::min(dt, 0.05);
}

GeodesicPhotonRay BlackHoleGR3DSolver::traceNullGeodesic(double impact_b_rs, double z_offset) const {
  // Exact 4th-order Runge-Kutta integration of Schwarzschild Null Geodesic Binet equation:
  //   d^2 u / d phi^2 + u = 1.5 * r_s * u^2   (units r_s = 1, u = 1/r!)
  // Start asymptotically far at r0 = 28 r_s (for 3D ray visualization) or 80 r_s (for exact deflection accuracy)
  GeodesicPhotonRay out{};
  out.impact_b_rs = impact_b_rs;
  const double abs_b = std::max(std::abs(impact_b_rs), 0.15);
  const double sgn = (impact_b_rs >= 0.0) ? 1.0 : -1.0;

  const double r0 = 60.0;
  double u = 1.0 / r0;
  double du = std::sqrt(std::max(0.0, 1.0 / (abs_b * abs_b) - u * u * (1.0 - u)));
  double phi = std::asin(std::clamp(abs_b / r0, 0.0, 0.999));

  const double dphi = 0.015;
  double min_r = r0;
  bool captured = false;

  auto rhs = [](double u_v, double du_v, double& out_u, double& out_du) {
    out_u = du_v;
    out_du = 1.5 * u_v * u_v - u_v;
  };

  out.points.reserve(140);
  // Map photon coordinates into 3D world space (scale: 1 r_s = 0.095 world units around origin!)
  constexpr float kWorldPerRs = 0.095f;
  for (int step = 0; step < 1100; ++step) {
    const double r = (u > 1.0e-5) ? (1.0 / u) : r0;
    if (r < 14.0 && (step % 4 == 0)) {
      // Incoming from -X toward +X, curving around origin in XZ/XY plane
      const double x_rs = -r * std::cos(phi);
      const double y_rs = sgn * r * std::sin(phi);
      out.points.push_back({
          static_cast<float>(x_rs * kWorldPerRs),
          static_cast<float>(y_rs * kWorldPerRs),
          static_cast<float>(z_offset * kWorldPerRs),
      });
    }
    double k1u, k1v, k2u, k2v, k3u, k3v, k4u, k4v;
    rhs(u, du, k1u, k1v);
    rhs(u + 0.5 * dphi * k1u, du + 0.5 * dphi * k1v, k2u, k2v);
    rhs(u + 0.5 * dphi * k2u, du + 0.5 * dphi * k2v, k3u, k3v);
    rhs(u + dphi * k3u, du + dphi * k3v, k4u, k4v);
    u += (dphi / 6.0) * (k1u + 2.0 * k2u + 2.0 * k3u + k4u);
    du += (dphi / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
    phi += dphi;

    if (u >= 1.0) {
      captured = true;
      min_r = 1.0;
      out.points.push_back({
          static_cast<float>(-std::cos(phi) * kWorldPerRs),
          static_cast<float>(sgn * std::sin(phi) * kWorldPerRs),
          static_cast<float>(z_offset * kWorldPerRs),
      });
      break;
    }
    if (u > 0.0) min_r = std::min(min_r, 1.0 / u);
    if (u <= 1.0 / r0 && du < 0.0) {
      phi += std::asin(std::clamp(abs_b * std::max(u, 0.0), 0.0, 0.999));
      break;
    }
  }

  out.captured = captured;
  out.min_r_rs = min_r;
  out.deflection_deg = std::max(0.0, (phi - kPi) * (180.0 / kPi));
  return out;
}

void BlackHoleGR3DSolver::recomputeRelativisticMetricsAndRays() {
  const double a = cfg_.spin_a;
  summary_.spin_a = a;
  summary_.horizon_r_rs = evalKerrHorizonOverRs(a);
  summary_.isco_r_rs = evalKerrIscoOverRs(a);
  summary_.photon_sphere_rs = evalKerrProgradePhotonOrbitOverRs(a);
  // Critical shadow radius: exact 3*sqrt(3)/2 = 2.598076 r_s for Schwarzschild (mildly shrinks to ~2.42 avg for Kerr)
  summary_.shadow_radius_rs = 1.5 * std::sqrt(3.0) * (1.0 - 0.045 * a * a);
  // Physical Schwarzschild radius r_s = 2.95325 km * (M / M_sun)
  summary_.schwarzschild_km = 2.95325 * cfg_.mass_solar;

  // Relativistic Keplerian orbital speed at peak disk radius r_peak = 1.36 * r_ISCO:
  // beta = v/c = 1 / sqrt(2 * r_rs - 1) capped smoothly below 0.65c
  const double r_peak = std::max(summary_.isco_r_rs * 1.36, 1.05);
  const double beta = std::clamp(1.0 / std::sqrt(std::max(2.0 * r_peak - 1.0, 1.3)), 0.05, 0.62);
  const double sin_i = std::sin(cfg_.inclination_deg * (kPi / 180.0));
  const double grav_z = std::sqrt(std::max(0.08, 1.0 - 1.0 / std::max(r_peak, 1.15)));
  const double gamma_lor = 1.0 / std::sqrt(std::max(0.15, 1.0 - beta * beta));
  summary_.max_doppler_g = grav_z / (gamma_lor * std::max(0.18, 1.0 - beta * sin_i));
  summary_.min_doppler_g = grav_z / (gamma_lor * (1.0 + beta * sin_i));
  summary_.disk_peak_temp_k = (cfg_.scenario == BlackHoleScenario::EhtM87Radio)
                                  ? 4200.0
                                  : (6200.0 + 4800.0 * a);
  // M87* shadow angular diameter scales linearly with mass (42 uas for 6.5e9 Msun at 16.8 Mpc)
  summary_.shadow_uas = 42.0 * (cfg_.mass_solar / 6.5e9);

  // Trace 24 exact RK4 null geodesics spanning impact parameters b in [-8.5 .. +8.5] r_s (including photon ring!)
  rays_.clear();
  const std::vector<double> bs = {
      -8.0, -5.8, -4.2, -3.2, -2.72, -2.62, -2.45, -1.6, -0.7,
       0.7,  1.6,  2.45, 2.62,  2.72,  3.2,  4.2,  5.8,  8.0
  };
  int cap = 0, len = 0;
  bool finite = true;
  for (double b : bs) {
    auto ray = traceNullGeodesic(b, 0.0);
    if (!std::isfinite(ray.deflection_deg) || !std::isfinite(ray.min_r_rs)) finite = false;
    if (ray.captured) cap++;
    else len++;
    rays_.push_back(std::move(ray));
  }
  summary_.rays_captured = cap;
  summary_.rays_lensed = len;
  summary_.all_finite = finite;
}

std::string BlackHoleGR3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{"
     << "\"scenario\":\"" << blackHoleScenarioName(cfg_.scenario) << "\","
     << "\"spin_a\":" << summary_.spin_a << ","
     << "\"incl_deg\":" << cfg_.inclination_deg << ","
     << "\"horizon_rs\":" << summary_.horizon_r_rs << ","
     << "\"isco_rs\":" << summary_.isco_r_rs << ","
     << "\"photon_rs\":" << summary_.photon_sphere_rs << ","
     << "\"shadow_rs\":" << summary_.shadow_radius_rs << ","
     << "\"g_max\":" << summary_.max_doppler_g << ","
     << "\"g_min\":" << summary_.min_doppler_g << ","
     << "\"beam_ratio\":" << std::pow(summary_.max_doppler_g / std::max(summary_.min_doppler_g, 0.05), 4.0) << ","
     << "\"peak_temp_k\":" << summary_.disk_peak_temp_k << ","
     << "\"shadow_uas\":" << summary_.shadow_uas << ","
     << "\"captured\":" << summary_.rays_captured << ","
     << "\"lensed\":" << summary_.rays_lensed << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string BlackHoleGR3DSolver::deflectionPlotJson() const {
  // Emit exact RK4 strong-field deflection angle delta_phi(b) vs weak-field Einstein 4GM/(c^2 b)!
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{\"b_crit\":" << summary_.shadow_radius_rs << ",\"pts\":[";
  bool first = true;
  const std::array<double, 12> bs = {2.61, 2.65, 2.75, 2.95, 3.3, 3.8, 4.5, 5.5, 7.0, 9.0, 12.0, 16.0};
  for (double b : bs) {
    auto r = traceNullGeodesic(b, 0.0);
    const double ein = evalEinsteinWeakDeflectionDeg(b);
    if (!first) os << ",";
    first = false;
    os << "[" << b << "," << r.deflection_deg << "," << ein << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms

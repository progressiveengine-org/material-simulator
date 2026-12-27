#include "physics/galaxy_merger_nbody_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 1.0;

inline double dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline double norm3(const std::array<double, 3>& a) {
  return std::sqrt(dot3(a, a));
}

// Deterministic hash PRNG (0..1) so CI tests & live renders are 100% reproducible!
double hash01(std::uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return static_cast<double>(x & 0x00ffffffu) / static_cast<double>(0x01000000u);
}
}  // namespace

double evalGalaxyCircularSpeed(double r, double m_bulge, double m_halo, double r_scale, double eps) {
  const double r2 = r * r;
  const double m_eff = m_bulge + m_halo * (r2 / (r2 + r_scale * r_scale));
  const double accel_r = kG * m_eff * r / std::pow(r2 + eps * eps, 1.5);
  return std::sqrt(std::max(0.0, r * accel_r));
}

GalaxyMergerScenario parseGalaxyMergerScenario(const std::string& name) {
  if (name == "milky_way_andromeda" || name == "andromeda" || name == "milkomeda") return GalaxyMergerScenario::MilkyWayAndromeda;
  if (name == "cartwheel_ring_galaxy" || name == "cartwheel" || name == "ring") return GalaxyMergerScenario::CartwheelRingGalaxy;
  if (name == "vera_rubin_dark_matter" || name == "dark_matter" || name == "rubin") return GalaxyMergerScenario::VeraRubinDarkMatter;
  return GalaxyMergerScenario::AntennaeTidalTails;
}

std::string galaxyMergerScenarioName(GalaxyMergerScenario s) {
  switch (s) {
    case GalaxyMergerScenario::AntennaeTidalTails: return "antennae_tidal_tails";
    case GalaxyMergerScenario::MilkyWayAndromeda: return "milky_way_andromeda";
    case GalaxyMergerScenario::CartwheelRingGalaxy: return "cartwheel_ring_galaxy";
    case GalaxyMergerScenario::VeraRubinDarkMatter: return "vera_rubin_dark_matter";
  }
  return "antennae_tidal_tails";
}

GalaxyMergerNBody3DSolver::GalaxyMergerNBody3DSolver(const GalaxyMergerConfig& cfg) {
  reset(cfg);
}

void GalaxyMergerNBody3DSolver::reset(const GalaxyMergerConfig& cfg, int warmup_frames) {
  cfg_ = cfg;
  cfg_.dark_matter_halo = std::clamp(cfg_.dark_matter_halo, 0.0, 2.2);
  cfg_.mass_ratio_b_a = std::clamp(cfg_.mass_ratio_b_a, 0.25, 1.25);
  cfg_.impact_param = std::clamp(cfg_.impact_param, 0.05, 2.8);
  cfg_.dyn_friction = std::clamp(cfg_.dyn_friction, 0.0, 0.45);
  cfg_.inclination_deg = std::clamp(cfg_.inclination_deg, 0.0, 85.0);

  m_bulge_a_ = 6.5;
  m_halo_a_ = 9.5 * cfg_.dark_matter_halo;
  m_bulge_b_ = m_bulge_a_ * cfg_.mass_ratio_b_a;
  m_halo_b_ = m_halo_a_ * cfg_.mass_ratio_b_a;

  stars_.clear();
  summary_ = GalaxyMergerSummary{};
  summary_.min_separation_kpc = 1.0e9;

  const double mA_tot = m_bulge_a_ + 0.55 * m_halo_a_;
  const double mB_tot = m_bulge_b_ + 0.55 * m_halo_b_;
  const double fA = mB_tot / std::max(0.1, mA_tot + mB_tot);
  const double fB = mA_tot / std::max(0.1, mA_tot + mB_tot);
  const double inc = cfg_.inclination_deg * (kPi / 180.0);

  has_companion_ = (cfg_.scenario != GalaxyMergerScenario::VeraRubinDarkMatter);

  if (cfg_.scenario == GalaxyMergerScenario::AntennaeTidalTails) {
    // Classic Toomre & Toomre (1972) prograde grazing encounter producing two sweeping 100-kpc tidal tails!
    const double b = cfg_.impact_param;
    const std::array<double, 3> rel_r = {4.2, 0.35, b};
    const std::array<double, 3> rel_v = {-2.15, -0.18, 0.55};
    for (int k = 0; k < 3; ++k) {
      rA_[k] = -fA * rel_r[k]; rB_[k] = fB * rel_r[k];
      vA_[k] = -fA * rel_v[k]; vB_[k] = fB * rel_v[k];
    }
    seedGalaxyDisk(0, kStarsA, rA_, vA_, m_bulge_a_, m_halo_a_, 1.55, 0.18, 0.12, false);
    seedGalaxyDisk(1, kStarsB, rB_, vB_, m_bulge_b_, m_halo_b_, 1.32, inc, -0.28, false);
  } else if (cfg_.scenario == GalaxyMergerScenario::MilkyWayAndromeda) {
    // Milkomeda deep merging encounter with Chandrasekhar friction pulling nuclei into a starburst core!
    const std::array<double, 3> rel_r = {3.8, 0.55, 0.72 * cfg_.impact_param};
    const std::array<double, 3> rel_v = {-1.85, -0.25, 0.35};
    for (int k = 0; k < 3; ++k) {
      rA_[k] = -fA * rel_r[k]; rB_[k] = fB * rel_r[k];
      vA_[k] = -fA * rel_v[k]; vB_[k] = fB * rel_v[k];
    }
    seedGalaxyDisk(0, kStarsA, rA_, vA_, m_bulge_a_, m_halo_a_, 1.65, 0.25, 0.0, false);
    seedGalaxyDisk(1, kStarsB, rB_, vB_, m_bulge_b_, m_halo_b_, 1.48, inc + 0.32, 0.42, false);
  } else if (cfg_.scenario == GalaxyMergerScenario::CartwheelRingGalaxy) {
    // Bullseye vertical plunge of compact intruder through face-on grand spiral -> expanding starburst ring!
    rA_ = {0.0, 0.0, 0.0}; vA_ = {0.0, 0.0, 0.0};
    rB_ = {0.12, 3.10, 0.08}; vB_ = {0.0, -3.15, 0.0};
    // 3200 stars total (2300 ring + 900 intruder) keeps every scenario at the same N-body resolution.
    seedGalaxyDisk(0, kStarsA + 500, rA_, vA_, m_bulge_a_, m_halo_a_, 1.75, 0.0, 0.0, false);
    seedGalaxyDisk(1, 900, rB_, vB_, m_bulge_b_ * 0.75, m_halo_b_ * 0.60, 0.62, 0.55, 0.2, false);
  } else {
    // Isolated Vera Rubin Dark-Matter Rotation Curve Grand-Design Spiral Galaxy!
    rA_ = {0.0, 0.0, 0.0}; vA_ = {0.0, 0.0, 0.0};
    rB_ = {100.0, 0.0, 0.0}; vB_ = {0.0, 0.0, 0.0};
    seedGalaxyDisk(0, kStarsA + kStarsB, rA_, vA_, m_bulge_a_, m_halo_a_, 2.15, 0.14, 0.0, false);
  }

  // Record exact initial binary core mechanical energy!
  if (has_companion_) {
    const std::array<double, 3> d = {rB_[0] - rA_[0], rB_[1] - rA_[1], rB_[2] - rA_[2]};
    const double sep = std::sqrt(dot3(d, d) + softening_ * softening_);
    init_core_energy_ = 0.5 * mA_tot * dot3(vA_, vA_) + 0.5 * mB_tot * dot3(vB_, vB_) - kG * mA_tot * mB_tot / sep;
  } else {
    init_core_energy_ = 0.0;
  }

  // Warm up cleanly right past pericenter so Antennae tidal tails / Cartwheel ring shine dramatically on Frame 1!
  const int warm = (warmup_frames >= 0) ? warmup_frames
                 : (cfg_.scenario == GalaxyMergerScenario::AntennaeTidalTails ? 150
                 : (cfg_.scenario == GalaxyMergerScenario::CartwheelRingGalaxy ? 105
                 : (cfg_.scenario == GalaxyMergerScenario::MilkyWayAndromeda ? 165 : 24)));
  for (int i = 0; i < warm; ++i) {
    step(0.025);
  }
  updateMetrics();
}

void GalaxyMergerNBody3DSolver::updateLiveControls(const GalaxyMergerConfig& cfg) {
  const bool changed =
      (std::abs(cfg.dark_matter_halo - cfg_.dark_matter_halo) > 0.03) ||
      (std::abs(cfg.mass_ratio_b_a - cfg_.mass_ratio_b_a) > 0.03) ||
      (std::abs(cfg.impact_param - cfg_.impact_param) > 0.04) ||
      (std::abs(cfg.dyn_friction - cfg_.dyn_friction) > 0.02) ||
      (std::abs(cfg.inclination_deg - cfg_.inclination_deg) > 1.0);
  if (changed) {
    reset(cfg);
  }
}

void GalaxyMergerNBody3DSolver::seedGalaxyDisk(
    int gal_id, int count, const std::array<double, 3>& cpos, const std::array<double, 3>& cvel,
    double m_bulge, double m_halo, double r_max, double tilt_x, double tilt_z, bool retrograde) {
  const double cx = std::cos(tilt_x), sx = std::sin(tilt_x);
  const double cz = std::cos(tilt_z), sz = std::sin(tilt_z);
  auto rot = [&](const std::array<double, 3>& p) -> std::array<double, 3> {
    // Rotate around X then Z
    const double y1 = cx * p[1] - sx * p[2];
    const double z1 = sx * p[1] + cx * p[2];
    const double x2 = cz * p[0] - sz * y1;
    const double y2 = sz * p[0] + cz * y1;
    return {x2, y2, z1};
  };

  const double spin = retrograde ? -1.0 : 1.0;
  for (int i = 0; i < count; ++i) {
    const std::uint32_t seed = static_cast<std::uint32_t>(gal_id * 100003 + i * 7919 + 17);
    const double u1 = hash01(seed);
    const double u2 = hash01(seed + 11);
    const double u3 = hash01(seed + 29);
    const double u4 = hash01(seed + 47);

    // Exponential-like radial profile with subtle 2-arm logarithmic spiral density wave!
    const double r = 0.14 + r_max * std::pow(u1, 0.72);
    const int arm = (i % 2);
    const double spiral_base = static_cast<double>(arm) * kPi + 2.45 * std::log(r / 0.14 + 1.0);
    const double scatter = (u2 - 0.5) * (0.68 + 0.95 * (r / r_max));
    const double theta = spiral_base + scatter;
    const double z_thick = (u3 - 0.5) * 0.11 * std::exp(-0.55 * r / r_max);

    const std::array<double, 3> ploc = {r * std::cos(theta), z_thick, r * std::sin(theta)};
    const double vc = evalGalaxyCircularSpeed(r, m_bulge, m_halo, r_halo_scale_, softening_);
    // Small random dispersion so disk stays warm & realistic
    const double v_disp = (u4 - 0.5) * 0.08 * vc;
    const std::array<double, 3> vloc = {
        -spin * (vc + v_disp) * std::sin(theta),
        (u3 - 0.5) * 0.04 * vc,
        spin * (vc + v_disp) * std::cos(theta)};

    const auto pw = rot(ploc);
    const auto vw = rot(vloc);

    GalaxyStar3D st{};
    st.pos = {static_cast<float>(cpos[0] + pw[0]), static_cast<float>(cpos[1] + pw[1]), static_cast<float>(cpos[2] + pw[2])};
    st.vel = {static_cast<float>(cvel[0] + vw[0]), static_cast<float>(cvel[1] + vw[1]), static_cast<float>(cvel[2] + vw[2])};
    st.galaxy_id = gal_id;
    st.radius_init = static_cast<float>(r);

    // Astrophysical Spectral Color Palette:
    // Galaxy A: Warm golden core -> electric sapphire-cyan young spiral arms + occasional pink H-II starburst knots!
    // Galaxy B: Luminous white-gold core -> vivid amethyst-rose / ice-cyan companion arms!
    const float rf = static_cast<float>(std::clamp(r / r_max, 0.0, 1.0));
    if (gal_id == 0) {
      if (u4 > 0.93 && rf > 0.25f) {
        st.rgb = {1.00f, 0.36f, 0.72f};  // H-alpha pink starburst nebula knot!
      } else {
        st.rgb = {1.00f - 0.78f * rf, 0.84f - 0.14f * rf, 0.44f + 0.56f * rf};  // Gold bulge -> sapphire arms!
      }
    } else {
      if (u4 > 0.92 && rf > 0.22f) {
        st.rgb = {0.35f, 0.96f, 1.00f};  // Hot O-type cyan supergiant!
      } else {
        st.rgb = {1.00f - 0.18f * rf, 0.80f - 0.42f * rf, 0.52f + 0.44f * rf};  // Amber-white -> coral-magenta arms!
      }
    }
    stars_.push_back(st);
  }
}

std::array<double, 3> GalaxyMergerNBody3DSolver::evalAccelOnStar(const std::array<double, 3>& p) const {
  auto contrib = [&](const std::array<double, 3>& c, double mb, double mh) -> std::array<double, 3> {
    const double dx = c[0] - p[0], dy = c[1] - p[1], dz = c[2] - p[2];
    const double r2 = dx * dx + dy * dy + dz * dz;
    const double m_eff = mb + mh * (r2 / (r2 + r_halo_scale_ * r_halo_scale_));
    const double inv_r3 = kG * m_eff / std::pow(r2 + softening_ * softening_, 1.5);
    return {dx * inv_r3, dy * inv_r3, dz * inv_r3};
  };
  auto a = contrib(rA_, m_bulge_a_, m_halo_a_);
  if (has_companion_) {
    const auto b = contrib(rB_, m_bulge_b_, m_halo_b_);
    a[0] += b[0]; a[1] += b[1]; a[2] += b[2];
  }
  return a;
}

void GalaxyMergerNBody3DSolver::stepSymplecticSubstep(double dt) {
  const double mA_tot = m_bulge_a_ + 0.55 * m_halo_a_;
  const double mB_tot = m_bulge_b_ + 0.55 * m_halo_b_;

  auto coreAccels = [&](std::array<double, 3>& aA, std::array<double, 3>& aB) {
    aA = {0.0, 0.0, 0.0}; aB = {0.0, 0.0, 0.0};
    if (!has_companion_) return;
    const std::array<double, 3> d = {rB_[0] - rA_[0], rB_[1] - rA_[1], rB_[2] - rA_[2]};
    const double r2 = dot3(d, d);
    const double inv_r3 = kG / std::pow(r2 + softening_ * softening_, 1.5);
    // Chandrasekhar dynamical friction proportional to overlapping halo density & relative velocity!
    const double overlap = std::exp(-r2 / 9.0);
    const double drag = cfg_.dyn_friction * overlap;
    const std::array<double, 3> dv = {vA_[0] - vB_[0], vA_[1] - vB_[1], vA_[2] - vB_[2]};
    for (int k = 0; k < 3; ++k) {
      aA[k] =  mB_tot * d[k] * inv_r3 - drag * dv[k];
      aB[k] = -mA_tot * d[k] * inv_r3 + drag * dv[k] * (mA_tot / std::max(0.1, mB_tot));
    }
  };

  // Symplectic Velocity-Verlet (Kick-Drift-Kick) on Twin Galactic Cores!
  std::array<double, 3> aA{}, aB{};
  coreAccels(aA, aB);
  for (int k = 0; k < 3; ++k) {
    vA_[k] += 0.5 * dt * aA[k];
    vB_[k] += 0.5 * dt * aB[k];
    rA_[k] += dt * vA_[k];
    rB_[k] += dt * vB_[k];
  }
  coreAccels(aA, aB);
  for (int k = 0; k < 3; ++k) {
    vA_[k] += 0.5 * dt * aA[k];
    vB_[k] += 0.5 * dt * aB[k];
  }

  // Symplectic Kick-Drift-Kick on all 3,200 N-Body Disk Stars!
  const float dtf = static_cast<float>(dt);
  for (auto& st : stars_) {
    const std::array<double, 3> p0 = {st.pos[0], st.pos[1], st.pos[2]};
    const auto a0 = evalAccelOnStar(p0);
    const double vx_half = st.vel[0] + 0.5 * dt * a0[0];
    const double vy_half = st.vel[1] + 0.5 * dt * a0[1];
    const double vz_half = st.vel[2] + 0.5 * dt * a0[2];
    const std::array<double, 3> p1 = {p0[0] + dt * vx_half, p0[1] + dt * vy_half, p0[2] + dt * vz_half};
    const auto a1 = evalAccelOnStar(p1);
    st.pos = {static_cast<float>(p1[0]), static_cast<float>(p1[1]), static_cast<float>(p1[2])};
    st.vel = {static_cast<float>(vx_half + 0.5 * dt * a1[0]),
              static_cast<float>(vy_half + 0.5 * dt * a1[1]),
              static_cast<float>(vz_half + 0.5 * dt * a1[2])};
    (void)dtf;
  }

  summary_.sim_time_myr += dt * 100.0;
}

void GalaxyMergerNBody3DSolver::step(double dt_frame) {
  const double dt_clamped = std::clamp(dt_frame, 1.0e-4, 0.032);
  constexpr int kSub = 4;
  const double dt = (dt_clamped * 0.72) / static_cast<double>(kSub);
  for (int s = 0; s < kSub; ++s) {
    stepSymplecticSubstep(dt);
  }
  updateMetrics();
}

void GalaxyMergerNBody3DSolver::updateMetrics() {
  summary_.star_count = static_cast<int>(stars_.size());
  // 1 sim length unit = 12 kpc, 1 sim velocity unit = 75 km/s
  constexpr double kKpc = 12.0;
  constexpr double kKms = 75.0;

  if (has_companion_) {
    const std::array<double, 3> d = {rB_[0] - rA_[0], rB_[1] - rA_[1], rB_[2] - rA_[2]};
    const double sep = norm3(d);
    summary_.core_separation_kpc = sep * kKpc;
    summary_.min_separation_kpc = std::min(summary_.min_separation_kpc, summary_.core_separation_kpc);
    summary_.merged = (summary_.core_separation_kpc < 6.5);

    const double mA_tot = m_bulge_a_ + 0.55 * m_halo_a_;
    const double mB_tot = m_bulge_b_ + 0.55 * m_halo_b_;
    const double sep_s = std::sqrt(dot3(d, d) + softening_ * softening_);
    const double cur_e = 0.5 * mA_tot * dot3(vA_, vA_) + 0.5 * mB_tot * dot3(vB_, vB_) - kG * mA_tot * mB_tot / sep_s;
    summary_.binary_energy_drift = std::abs(cur_e - init_core_energy_) / std::max(1.0, std::abs(init_core_energy_));
  } else {
    summary_.core_separation_kpc = 0.0;
    summary_.min_separation_kpc = 0.0;
    summary_.merged = false;
    summary_.binary_energy_drift = 0.0;
  }

  // Rotation curve speeds at r = 1.50 sim units (= 18 kpc outer disk!)
  summary_.outer_v_kms = evalGalaxyCircularSpeed(1.50, m_bulge_a_, m_halo_a_, r_halo_scale_, softening_) * kKms;
  summary_.kepler_v_kms = evalGalaxyCircularSpeed(1.50, m_bulge_a_, 0.0, r_halo_scale_, softening_) * kKms;

  // Measure tidal tail radial extent (95th percentile distance from center of mass) & ejected star count!
  std::vector<double> dists;
  dists.reserve(stars_.size());
  int tidal_cnt = 0;
  bool ok = true;
  for (const auto& st : stars_) {
    const double d = std::sqrt(st.pos[0] * st.pos[0] + st.pos[1] * st.pos[1] + st.pos[2] * st.pos[2]);
    if (!std::isfinite(d)) ok = false;
    dists.push_back(d);
    if (d > 2.45) ++tidal_cnt;
  }
  if (!dists.empty()) {
    std::sort(dists.begin(), dists.end());
    summary_.tidal_tail_extent_kpc = dists[static_cast<std::size_t>(0.95 * static_cast<double>(dists.size() - 1))] * kKpc;
  }
  summary_.escaped_tidal_stars = tidal_cnt;
  // Tidally compressed starburst SFR peaks sharply at close pericenter pass (3 M_sun/yr baseline -> 85 M_sun/yr starburst!)
  const double prox = has_companion_ ? std::exp(-std::pow(summary_.core_separation_kpc / 18.0, 2.0)) : 0.0;
  summary_.starburst_rate_msun_yr = 2.8 + 82.0 * prox;
  summary_.all_finite = ok;
}

std::string GalaxyMergerNBody3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"t_myr\":%.1f,\"sep_kpc\":%.1f,\"min_sep\":%.1f,"
      "\"v_outer\":%.1f,\"v_kepler\":%.1f,\"tail_kpc\":%.1f,\"sfr\":%.1f,"
      "\"stars\":%d,\"tidal_stars\":%d,\"dm_halo\":%.2f,\"e_drift\":%.2e,"
      "\"merged\":%s,\"all_finite\":%s}",
      galaxyMergerScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time_myr, summary_.core_separation_kpc, summary_.min_separation_kpc,
      summary_.outer_v_kms, summary_.kepler_v_kms, summary_.tidal_tail_extent_kpc,
      summary_.starburst_rate_msun_yr, summary_.star_count, summary_.escaped_tidal_stars,
      cfg_.dark_matter_halo, summary_.binary_energy_drift,
      summary_.merged ? "true" : "false", summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string GalaxyMergerNBody3DSolver::rotationCurvePlotJson() const {
  // Vera Rubin Galactic Rotation Curve v(r) [km/s]: Full Dark-Matter Halo (Cyan) vs Baryonic Keplerian (Amber)!
  constexpr double kKpc = 12.0;
  constexpr double kKms = 75.0;
  std::ostringstream os;
  os << "{\"dm_halo\":" << cfg_.dark_matter_halo << ",\"pts\":[";
  constexpr int kN = 32;
  for (int i = 1; i <= kN; ++i) {
    const double r = 0.08 + 2.15 * (static_cast<double>(i) / static_cast<double>(kN));
    const double v_dm = evalGalaxyCircularSpeed(r, m_bulge_a_, m_halo_a_, r_halo_scale_, softening_) * kKms;
    const double v_kep = evalGalaxyCircularSpeed(r, m_bulge_a_, 0.0, r_halo_scale_, softening_) * kKms;
    if (i > 1) os << ",";
    os << "{\"r\":" << (r * kKpc) << ",\"v_dm\":" << v_dm << ",\"v_kep\":" << v_kep << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms

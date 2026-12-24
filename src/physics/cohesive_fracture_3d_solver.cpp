// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cohesive_fracture_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <queue>

namespace ms {

namespace {

using Vec3 = std::array<double, 3>;

inline Vec3 vadd(const Vec3& a, const Vec3& b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec3 vsub(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 vmul(const Vec3& a, double s) noexcept { return {a[0] * s, a[1] * s, a[2] * s}; }
inline double vdot(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 vcross(const Vec3& a, const Vec3& b) noexcept {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double vnorm(const Vec3& a) noexcept { return std::sqrt(vdot(a, a)); }

// Rotate vector v by unit quaternion q = (qx, qy, qz, qw)
inline Vec3 quatRotate(const std::array<double, 4>& q, const Vec3& v) noexcept {
  const Vec3 u{q[0], q[1], q[2]};
  const double s = q[3];
  const Vec3 t = vmul(vcross(u, v), 2.0);
  return vadd(vadd(v, vmul(t, s)), vcross(u, t));
}

inline void quatIntegrate(std::array<double, 4>& q, const Vec3& w, double dt) noexcept {
  // dq/dt = 0.5 * (wx, wy, wz, 0) * q
  const double dq0 = 0.5 * (w[0] * q[3] + w[1] * q[2] - w[2] * q[1]);
  const double dq1 = 0.5 * (w[1] * q[3] + w[2] * q[0] - w[0] * q[2]);
  const double dq2 = 0.5 * (w[2] * q[3] + w[0] * q[1] - w[1] * q[0]);
  const double dq3 = 0.5 * (-w[0] * q[0] - w[1] * q[1] - w[2] * q[2]);
  q[0] += dq0 * dt;
  q[1] += dq1 * dt;
  q[2] += dq2 * dt;
  q[3] += dq3 * dt;
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n > 1e-12) {
    q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
  } else {
    q = {0.0, 0.0, 0.0, 1.0};
  }
}

inline void applyImpulseAtWorldPoint(CohesiveFragment3D& f, const Vec3& J, const Vec3& r_world) noexcept {
  if (f.anchored) return;
  const double inv_m = 1.0 / std::max(1e-4, f.mass_kg);
  f.vx += J[0] * inv_m;
  f.vy += J[1] * inv_m;
  f.vz += J[2] * inv_m;
  const Vec3 tau = vcross(r_world, J);
  // Diagonal inertia approximation in world frame (accurate for near-cubic / mildly elongated shards)
  f.wx += tau[0] * f.inv_inertia[0];
  f.wy += tau[1] * f.inv_inertia[1];
  f.wz += tau[2] * f.inv_inertia[2];
}

}  // namespace

CohesiveFracturePreset3D parseCohesiveFracturePreset3D(std::string_view name) noexcept {
  if (name == "tempered_glass" || name == "glass" || name == "glass_shatter") {
    return CohesiveFracturePreset3D::TemperedGlassShatter;
  }
  if (name == "ceramic_tile" || name == "ceramic" || name == "sic_spall") {
    return CohesiveFracturePreset3D::CeramicTileSpall;
  }
  if (name == "cast_lug" || name == "lug" || name == "steel_lug") {
    return CohesiveFracturePreset3D::CastLugOverloadSnap;
  }
  return CohesiveFracturePreset3D::NotchedConcreteBeam;
}

CohesiveFracture3DSolver::CohesiveFracture3DSolver(const CohesiveFracture3DConfig& cfg) : cfg_(cfg) {
  reset();
}

void CohesiveFracture3DSolver::configure(const CohesiveFracture3DConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void CohesiveFracture3DSolver::reset() {
  time_s_ = 0.0;
  floor_y_ = 0.0;
  last_floor_contacts_ = 0;
  last_shard_contacts_ = 0;
  frags_.clear();
  ifaces_.clear();
  sparks_.clear();

  const double e_scale = std::clamp(cfg_.impact_energy_scale, 0.2, 3.0);
  const double k_scale = std::clamp(cfg_.fracture_toughness_scale, 0.25, 3.0);

  int nx = 8, ny = 3, nz = 2;
  double lx = 0.64, ly = 0.16, lz = 0.12;
  double y_base = 0.34;
  double rho = 2400.0;
  double ft_pa = 3.2e6 * k_scale;
  double shear_pa = 5.4e6 * k_scale;
  double gc1 = 95.0 * k_scale;
  double gc2 = 220.0 * k_scale;
  double kn_pa_m = 4.2e9;
  bool has_top_notch = false;

  if (cfg_.preset == CohesiveFracturePreset3D::TemperedGlassShatter) {
    nx = 6; ny = 5; nz = 1;
    lx = 0.48; ly = 0.40; lz = 0.028;
    y_base = 0.24;
    rho = 2500.0;
    ft_pa = 1.6e6 * k_scale;  // Tempered glass releases stored strain energy rapidly once initiated
    shear_pa = 2.8e6 * k_scale;
    gc1 = 18.0 * k_scale;
    gc2 = 42.0 * k_scale;
    kn_pa_m = 3.5e9;
  } else if (cfg_.preset == CohesiveFracturePreset3D::CeramicTileSpall) {
    nx = 5; ny = 4; nz = 2;
    lx = 0.36; ly = 0.30; lz = 0.065;
    y_base = 0.26;
    rho = 3160.0;
    ft_pa = 4.5e6 * k_scale;
    shear_pa = 8.2e6 * k_scale;
    gc1 = 55.0 * k_scale;
    gc2 = 130.0 * k_scale;
    kn_pa_m = 5.8e9;
  } else if (cfg_.preset == CohesiveFracturePreset3D::CastLugOverloadSnap) {
    nx = 7; ny = 3; nz = 2;
    lx = 0.49; ly = 0.18; lz = 0.11;
    y_base = 0.32;
    rho = 7200.0;
    ft_pa = 12.0e6 * k_scale;
    shear_pa = 18.0e6 * k_scale;
    gc1 = 380.0 * k_scale;
    gc2 = 680.0 * k_scale;
    kn_pa_m = 1.1e10;
    has_top_notch = true;
  } else {
    has_top_notch = true;
  }

  const double sx = lx / static_cast<double>(nx);
  const double sy = ly / static_cast<double>(ny);
  const double sz = lz / static_cast<double>(nz);
  const double vol = sx * sy * sz;

  std::vector<int> grid_id(static_cast<std::size_t>(nx * ny * nz), -1);
  auto gid = [&](int ix, int iy, int iz) {
    return static_cast<std::size_t>((iz * ny + iy) * nx + ix);
  };

  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        CohesiveFragment3D f;
        f.id = static_cast<int>(frags_.size());
        f.gx = ix; f.gy = iy; f.gz = iz;
        f.sx = sx * 0.96;
        f.sy = sy * 0.96;
        f.sz = sz * 0.96;
        f.mass_kg = std::max(0.02, rho * vol);
        const double ix_i = std::max(1e-6, (f.mass_kg / 12.0) * (f.sy * f.sy + f.sz * f.sz));
        const double iy_i = std::max(1e-6, (f.mass_kg / 12.0) * (f.sx * f.sx + f.sz * f.sz));
        const double iz_i = std::max(1e-6, (f.mass_kg / 12.0) * (f.sx * f.sx + f.sy * f.sy));
        f.inv_inertia = {1.0 / ix_i, 1.0 / iy_i, 1.0 / iz_i};
        f.bounding_radius = 0.5 * std::sqrt(f.sx * f.sx + f.sy * f.sy + f.sz * f.sz);

        f.x = -0.5 * lx + (static_cast<double>(ix) + 0.5) * sx;
        f.y = y_base + (static_cast<double>(iy) + 0.5) * sy;
        f.z = -0.5 * lz + (static_cast<double>(iz) + 0.5) * sz;

        // Boundary support conditions matching each mechanical test fixture
        if (cfg_.preset == CohesiveFracturePreset3D::NotchedConcreteBeam) {
          // 3-point bending supports on left & right ends
          f.anchored = (ix == 0 || ix == nx - 1) && (iy == 0);
        } else if (cfg_.preset == CohesiveFracturePreset3D::TemperedGlassShatter ||
                   cfg_.preset == CohesiveFracturePreset3D::CeramicTileSpall) {
          // Clamped perimeter frame along left and right vertical rails
          f.anchored = (ix == 0 || ix == nx - 1);
        } else {
          // Cantilevered engine lug bolted on left mounting flange
          f.anchored = (ix == 0);
        }

        grid_id[gid(ix, iy, iz)] = f.id;
        frags_.push_back(f);
      }
    }
  }

  // Create bilinear cohesive zone interfaces between every pair of adjacent 3D solid cells
  auto addInterface = [&](int id_a, int id_b, const Vec3& dir, double area, bool weakened_notch) {
    const auto& a = frags_[static_cast<std::size_t>(id_a)];
    const auto& b = frags_[static_cast<std::size_t>(id_b)];
    CohesiveInterface3D ic;
    ic.cell_a = id_a;
    ic.cell_b = id_b;
    ic.normal_a = dir;
    ic.local_ra = {0.5 * (b.x - a.x), 0.5 * (b.y - a.y), 0.5 * (b.z - a.z)};
    ic.local_rb = {-ic.local_ra[0], -ic.local_ra[1], -ic.local_ra[2]};
    ic.face_area_m2 = area;
    const double notch_mul = weakened_notch ? 0.30 : 1.0;
    ic.tensile_strength_pa = ft_pa * notch_mul;
    ic.shear_cohesion_pa = shear_pa * notch_mul;
    ic.gc_mode1_j_m2 = gc1 * notch_mul;
    ic.gc_mode2_j_m2 = gc2 * notch_mul;
    ic.stiffness_pa_m = kn_pa_m;
    ifaces_.push_back(ic);
  };

  const int notch_x = (cfg_.preset == CohesiveFracturePreset3D::CastLugOverloadSnap) ? 1 : (nx / 2 - 1);
  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const int a = grid_id[gid(ix, iy, iz)];
        if (ix + 1 < nx) {
          const bool is_notch = has_top_notch && (ix == notch_x) && (iy == ny - 1 || iy == 0);
          addInterface(a, grid_id[gid(ix + 1, iy, iz)], {1.0, 0.0, 0.0}, sy * sz, is_notch);
        }
        if (iy + 1 < ny) {
          addInterface(a, grid_id[gid(ix, iy + 1, iz)], {0.0, 1.0, 0.0}, sx * sz, false);
        }
        if (iz + 1 < nz) {
          addInterface(a, grid_id[gid(ix, iy, iz + 1)], {0.0, 0.0, 1.0}, sx * sy, false);
        }
      }
    }
  }

  // Configure rigid 3D steel impactor driving the fracture
  impactor_.active = true;
  if (cfg_.preset == CohesiveFracturePreset3D::TemperedGlassShatter ||
      cfg_.preset == CohesiveFracturePreset3D::CeramicTileSpall) {
    impactor_.radius = 0.048;
    impactor_.mass_kg = (cfg_.preset == CohesiveFracturePreset3D::CeramicTileSpall) ? 5.5 : 2.8;
    impactor_.x = 0.0;
    impactor_.y = y_base + 0.50 * ly;
    impactor_.z = 0.5 * lz + impactor_.radius + 0.045;
    impactor_.vx = 0.0;
    impactor_.vy = 0.0;
    impactor_.vz = -16.5 * std::sqrt(e_scale);
  } else if (cfg_.preset == CohesiveFracturePreset3D::CastLugOverloadSnap) {
    impactor_.radius = 0.055;
    impactor_.mass_kg = 16.0;
    impactor_.x = 0.30 * lx;
    impactor_.y = y_base + ly + impactor_.radius + 0.03;
    impactor_.z = 0.0;
    impactor_.vx = 1.5;
    impactor_.vy = -18.0 * std::sqrt(e_scale);
    impactor_.vz = 0.0;
  } else {
    // Drop-weight striker hitting center of notched concrete beam from above
    impactor_.radius = 0.055;
    impactor_.mass_kg = 11.5;
    impactor_.x = 0.0;
    impactor_.y = y_base + ly + impactor_.radius + 0.03;
    impactor_.z = 0.0;
    impactor_.vx = 0.0;
    impactor_.vy = -13.5 * std::sqrt(e_scale);
    impactor_.vz = 0.0;
  }

  updateConnectedClusters();
  refreshSummary();
}

void CohesiveFracture3DSolver::stepSub(double dt) {
  const std::size_t nf = frags_.size();
  std::vector<Vec3> forces(nf, {0.0, 0.0, 0.0});
  std::vector<Vec3> torques(nf, {0.0, 0.0, 0.0});

  // 1. Gravity + aerodynamic drag on unanchored fragments
  for (std::size_t i = 0; i < nf; ++i) {
    if (frags_[i].anchored) continue;
    forces[i][1] -= frags_[i].mass_kg * 9.81;
    forces[i][0] -= 0.08 * frags_[i].vx;
    forces[i][1] -= 0.08 * frags_[i].vy;
    forces[i][2] -= 0.08 * frags_[i].vz;
    frags_[i].damage_max *= 0.999;
  }

  // 2. Evaluate all 3D Cohesive Zone Interfaces (Mixed-Mode Bilinear Traction-Separation + Split!)
  bool any_new_split = false;
  for (auto& ic : ifaces_) {
    if (ic.broken) continue;
    auto& a = frags_[static_cast<std::size_t>(ic.cell_a)];
    auto& b = frags_[static_cast<std::size_t>(ic.cell_b)];

    const Vec3 ra_w = quatRotate(a.quat, ic.local_ra);
    const Vec3 rb_w = quatRotate(b.quat, ic.local_rb);
    const Vec3 pa = {a.x + ra_w[0], a.y + ra_w[1], a.z + ra_w[2]};
    const Vec3 pb = {b.x + rb_w[0], b.y + rb_w[1], b.z + rb_w[2]};
    const Vec3 delta = vsub(pb, pa);  // Opening vector A -> B

    const Vec3 n_w = quatRotate(a.quat, ic.normal_a);
    const double dn = vdot(delta, n_w);
    const Vec3 dt_vec = vsub(delta, vmul(n_w, dn));
    const double dt_mag = vnorm(dt_vec);

    // Relative velocity at interface point for Kelvin-Voigt structural damping
    const Vec3 va_p = vadd({a.vx, a.vy, a.vz}, vcross({a.wx, a.wy, a.wz}, ra_w));
    const Vec3 vb_p = vadd({b.vx, b.vy, b.vz}, vcross({b.wx, b.wy, b.wz}, rb_w));
    const Vec3 vrel = vsub(vb_p, va_p);

    // Mixed-mode effective opening delta_m (Ortiz-Pandolfi beta = 0.85)
    constexpr double kBeta = 0.85;
    const double dn_pos = std::max(0.0, dn);
    const double dm = std::sqrt(dn_pos * dn_pos + (kBeta * dt_mag) * (kBeta * dt_mag));
    ic.opening_mm = dm * 1000.0;

    // Physically calibrated cohesive opening thresholds (meters) with CFL-safe restoring stiffness
    const double d0_base = (cfg_.preset == CohesiveFracturePreset3D::CastLugOverloadSnap)
        ? 0.0022
        : ((cfg_.preset == CohesiveFracturePreset3D::TemperedGlassShatter) ? 0.0005 : 0.0009);
    const double tough = std::clamp(cfg_.fracture_toughness_scale, 0.25, 3.0);
    const double notch_factor = (ic.tensile_strength_pa < 2.0e6 && cfg_.preset != CohesiveFracturePreset3D::TemperedGlassShatter) ? 0.45 : 1.0;
    const double d0 = std::max(0.00025, d0_base * tough * notch_factor);
    const double mix_ratio = (dm > 1e-12) ? ((kBeta * dt_mag) / dm) : 0.0;
    const double mode_ratio = ic.gc_mode2_j_m2 / std::max(1.0, ic.gc_mode1_j_m2);
    const double df = d0 * (2.8 + 1.4 * (mode_ratio - 1.0) * mix_ratio * mix_ratio);

    if (dm > d0) {
      const double d_cand = (dm >= df) ? 1.0 : ((df * (dm - d0)) / std::max(1e-12, dm * (df - d0)));
      ic.damage = std::clamp(std::max(ic.damage, d_cand), 0.0, 1.0);
    }

    const double one_minus_d = 1.0 - ic.damage;
    a.damage_max = std::max(a.damage_max, ic.damage);
    b.damage_max = std::max(b.damage_max, ic.damage);

    if (ic.damage >= 0.999) {
      // PHYSICAL SPLIT! Interface completely separates and exposes fresh 3D fracture surfaces
      ic.broken = true;
      ic.damage = 1.0;
      ic.traction_mpa = 0.0;
      ++a.broken_face_count;
      ++b.broken_face_count;
      any_new_split = true;

      if (sparks_.size() < 96) {
        const Vec3 mid = vmul(vadd(pa, pb), 0.5);
        const Vec3 sv = vmul(vadd(va_p, vb_p), 0.5);
        CohesiveCrackSpark3D sp;
        sp.x = mid[0]; sp.y = mid[1]; sp.z = mid[2];
        sp.vx = sv[0] + n_w[0] * 1.4;
        sp.vy = sv[1] + 1.2;
        sp.vz = sv[2] + n_w[2] * 1.4;
        sp.life = 1.0;
        sparks_.push_back(sp);
      }
      continue;
    }

    // Unconditionally CFL-safe cohesive stiffness K_spring <= 0.08 * m_min / dt^2
    const double m_min = std::min(a.mass_kg, b.mass_kg);
    const double k_cfl_cap = (0.08 * m_min) / std::max(1e-8, dt * dt);
    const double k_spring = std::min(ic.stiffness_pa_m * ic.face_area_m2 * 0.02, k_cfl_cap);
    const double k_n_act = (dn < 0.0) ? k_spring : (k_spring * one_minus_d);
    const double k_t_act = k_spring * 0.45 * one_minus_d;
    const double c_damp = 2.0 * 0.28 * std::sqrt(k_spring * m_min);

    Vec3 f_on_a = vadd(vmul(n_w, k_n_act * dn), vmul(dt_vec, k_t_act));
    f_on_a = vadd(f_on_a, vmul(vrel, c_damp));

    // Clamp peak restoring force to CFL stability ceiling
    const double f_max = std::max(a.mass_kg, b.mass_kg) * 2.5e4;
    const double f_mag = vnorm(f_on_a);
    if (f_mag > f_max) f_on_a = vmul(f_on_a, f_max / f_mag);

    ic.traction_mpa = (f_mag / std::max(1e-6, ic.face_area_m2)) * 1e-6;
    a.peak_stress_mpa = std::max(a.peak_stress_mpa, ic.traction_mpa);
    b.peak_stress_mpa = std::max(b.peak_stress_mpa, ic.traction_mpa);

    // Rotational alignment spring across intact bond (prevents unphysical twist while intact)
    const Vec3 w_rel = {b.wx - a.wx, b.wy - a.wy, b.wz - a.wz};
    const double k_rot_damp = 0.004 * one_minus_d * std::min(a.mass_kg, b.mass_kg);
    const Vec3 tau_align = vmul(w_rel, k_rot_damp);

    forces[static_cast<std::size_t>(ic.cell_a)] = vadd(forces[static_cast<std::size_t>(ic.cell_a)], f_on_a);
    forces[static_cast<std::size_t>(ic.cell_b)] = vsub(forces[static_cast<std::size_t>(ic.cell_b)], f_on_a);
    torques[static_cast<std::size_t>(ic.cell_a)] = vadd(torques[static_cast<std::size_t>(ic.cell_a)], vadd(vcross(ra_w, f_on_a), tau_align));
    torques[static_cast<std::size_t>(ic.cell_b)] = vsub(torques[static_cast<std::size_t>(ic.cell_b)], vadd(vcross(rb_w, f_on_a), tau_align));
  }

  // 3. Symplectic integration of fragment velocities & poses
  for (std::size_t i = 0; i < nf; ++i) {
    auto& f = frags_[i];
    if (f.anchored) continue;
    const double inv_m = 1.0 / std::max(1e-4, f.mass_kg);
    f.vx += forces[i][0] * inv_m * dt;
    f.vy += forces[i][1] * inv_m * dt;
    f.vz += forces[i][2] * inv_m * dt;
    f.wx = (f.wx + torques[i][0] * f.inv_inertia[0] * dt) * 0.996;
    f.wy = (f.wy + torques[i][1] * f.inv_inertia[1] * dt) * 0.996;
    f.wz = (f.wz + torques[i][2] * f.inv_inertia[2] * dt) * 0.996;

    // Velocity safety clamp
    const double spd = std::sqrt(f.vx * f.vx + f.vy * f.vy + f.vz * f.vz);
    if (spd > 32.0) {
      const double s = 32.0 / spd;
      f.vx *= s; f.vy *= s; f.vz *= s;
    }
    const double wspd = std::sqrt(f.wx * f.wx + f.wy * f.wy + f.wz * f.wz);
    if (wspd > 35.0) {
      const double s = 35.0 / wspd;
      f.wx *= s; f.wy *= s; f.wz *= s;
    }

    f.x += f.vx * dt;
    f.y += f.vy * dt;
    f.z += f.vz * dt;
    quatIntegrate(f.quat, {f.wx, f.wy, f.wz}, dt);
  }

  // 4. Rigid 3D Impactor Motion + Sphere-vs-Fragment Impulse Contact
  if (impactor_.active) {
    impactor_.vy -= 9.81 * dt;
    impactor_.x += impactor_.vx * dt;
    impactor_.y += impactor_.vy * dt;
    impactor_.z += impactor_.vz * dt;
    if (impactor_.y - impactor_.radius < floor_y_) {
      impactor_.y = floor_y_ + impactor_.radius;
      if (impactor_.vy < 0.0) impactor_.vy = -0.35 * impactor_.vy;
      impactor_.vx *= 0.92;
      impactor_.vz *= 0.92;
    }
    for (auto& f : frags_) {
      const Vec3 d = {f.x - impactor_.x, f.y - impactor_.y, f.z - impactor_.z};
      const double dist = vnorm(d);
      const double min_d = impactor_.radius + 0.68 * f.bounding_radius;
      if (dist < min_d && dist > 1e-9) {
        const Vec3 n = vmul(d, 1.0 / dist);
        const double pen = min_d - dist;
        const Vec3 r_frag = vmul(n, -0.5 * f.bounding_radius);
        const Vec3 v_frag = vadd({f.vx, f.vy, f.vz}, vcross({f.wx, f.wy, f.wz}, r_frag));
        const Vec3 v_rel = vsub(v_frag, {impactor_.vx, impactor_.vy, impactor_.vz});
        const double vn = vdot(v_rel, n);
        if (vn < 0.0) {
          const double inv_ma = f.anchored ? 0.0 : (1.0 / f.mass_kg);
          const double inv_mb = 1.0 / std::max(0.1, impactor_.mass_kg);
          const double jn = -(1.0 + 0.35) * vn / std::max(1e-6, inv_ma + inv_mb);
          const Vec3 J = vmul(n, jn);
          applyImpulseAtWorldPoint(f, J, r_frag);
          impactor_.vx -= J[0] * inv_mb;
          impactor_.vy -= J[1] * inv_mb;
          impactor_.vz -= J[2] * inv_mb;
        }
        if (!f.anchored) {
          f.x += n[0] * pen * 0.7;
          f.y += n[1] * pen * 0.7;
          f.z += n[2] * pen * 0.7;
        }
      }
    }
  }

  // 5. 8-Corner OBB-vs-Floor Contact with Restitution & Coulomb Friction (spinning/bouncing rubble!)
  last_floor_contacts_ = 0;
  const double mu_f = std::clamp(cfg_.friction_mu, 0.05, 1.2);
  const double rest = std::clamp(cfg_.restitution, 0.0, 0.85);
  for (auto& f : frags_) {
    if (f.anchored) continue;
    if (f.y - f.bounding_radius > floor_y_ + 0.002) continue;

    double deepest_pen = 0.0;
    Vec3 contact_r{0.0, 0.0, 0.0};
    int hits = 0;
    const double hx = 0.5 * f.sx, hy = 0.5 * f.sy, hz = 0.5 * f.sz;
    for (int sx_s : {-1, 1}) {
      for (int sy_s : {-1, 1}) {
        for (int sz_s : {-1, 1}) {
          const Vec3 r = quatRotate(f.quat, {sx_s * hx, sy_s * hy, sz_s * hz});
          const double wy = f.y + r[1];
          if (wy < floor_y_) {
            const double pen = floor_y_ - wy;
            ++hits;
            if (pen > deepest_pen) {
              deepest_pen = pen;
              contact_r = r;
            }
          }
        }
      }
    }
    if (hits > 0) {
      ++last_floor_contacts_;
      f.y += deepest_pen;
      const Vec3 vc = vadd({f.vx, f.vy, f.vz}, vcross({f.wx, f.wy, f.wz}, contact_r));
      if (vc[1] < 0.0) {
        const Vec3 r_cross_n = vcross(contact_r, {0.0, 1.0, 0.0});
        const double ang_term =
            r_cross_n[0] * r_cross_n[0] * f.inv_inertia[0] +
            r_cross_n[1] * r_cross_n[1] * f.inv_inertia[1] +
            r_cross_n[2] * r_cross_n[2] * f.inv_inertia[2];
        const double e_eff = (std::abs(vc[1]) < 0.35) ? 0.0 : rest;
        const double jn = -(1.0 + e_eff) * vc[1] / ((1.0 / f.mass_kg) + ang_term);

        // Tangential Coulomb sliding friction impulse
        const Vec3 vt{vc[0], 0.0, vc[2]};
        const double vt_mag = vnorm(vt);
        Vec3 J{0.0, jn, 0.0};
        if (vt_mag > 1e-5) {
          const Vec3 t_dir = vmul(vt, 1.0 / vt_mag);
          const double jt_unc = vt_mag / ((1.0 / f.mass_kg) + 0.5 * ang_term);
          const double jt = std::min(jt_unc, mu_f * jn);
          J[0] -= t_dir[0] * jt;
          J[2] -= t_dir[2] * jt;
        }
        applyImpulseAtWorldPoint(f, J, contact_r);
      }
      // Rolling / resting damping when multiple corners sit flat on the floor
      if (hits >= 3) {
        f.wx *= 0.82; f.wy *= 0.82; f.wz *= 0.82;
      }
    }
  }

  // 6. Fragment-to-Fragment 3D Collisions + Coulomb Friction (detached shards collide & stack!)
  last_shard_contacts_ = 0;
  for (std::size_t i = 0; i < nf; ++i) {
    for (std::size_t j = i + 1; j < nf; ++j) {
      auto& a = frags_[i];
      auto& b = frags_[j];
      if (a.anchored && b.anchored) continue;
      // Skip adjacent cells that still belong to the same intact bonded cluster
      if (a.cluster_id == b.cluster_id) continue;

      const Vec3 d = {b.x - a.x, b.y - a.y, b.z - a.z};
      const double r_sum = 0.74 * (a.bounding_radius + b.bounding_radius);
      const double d2 = vdot(d, d);
      if (d2 >= r_sum * r_sum || d2 < 1e-12) continue;

      ++last_shard_contacts_;
      const double dist = std::sqrt(d2);
      const Vec3 n = vmul(d, 1.0 / dist);
      const double pen = r_sum - dist;

      const double inv_ma = a.anchored ? 0.0 : (1.0 / a.mass_kg);
      const double inv_mb = b.anchored ? 0.0 : (1.0 / b.mass_kg);
      const double inv_sum = std::max(1e-6, inv_ma + inv_mb);

      // Positional separation
      const double corr = 0.65 * pen / inv_sum;
      if (!a.anchored) { a.x -= n[0] * corr * inv_ma; a.y -= n[1] * corr * inv_ma; a.z -= n[2] * corr * inv_ma; }
      if (!b.anchored) { b.x += n[0] * corr * inv_mb; b.y += n[1] * corr * inv_mb; b.z += n[2] * corr * inv_mb; }

      const Vec3 ra = vmul(n, 0.5 * a.bounding_radius);
      const Vec3 rb = vmul(n, -0.5 * b.bounding_radius);
      const Vec3 va = vadd({a.vx, a.vy, a.vz}, vcross({a.wx, a.wy, a.wz}, ra));
      const Vec3 vb = vadd({b.vx, b.vy, b.vz}, vcross({b.wx, b.wy, b.wz}, rb));
      const Vec3 vrel = vsub(vb, va);
      const double vn = vdot(vrel, n);
      if (vn < 0.0) {
        const double jn = -(1.0 + rest) * vn / inv_sum;
        Vec3 J = vmul(n, jn);
        const Vec3 vt = vsub(vrel, vmul(n, vn));
        const double vt_mag = vnorm(vt);
        if (vt_mag > 1e-5) {
          const double jt = std::min(vt_mag / inv_sum, mu_f * jn);
          J = vsub(J, vmul(vt, jt / vt_mag));
        }
        applyImpulseAtWorldPoint(a, vmul(J, -1.0), ra);
        applyImpulseAtWorldPoint(b, J, rb);
      }
    }
  }

  // 7. Advance fracture crack-tip sparks
  for (auto& sp : sparks_) {
    if (sp.life <= 0.0) continue;
    sp.vy -= 9.81 * dt;
    sp.x += sp.vx * dt;
    sp.y = std::max(floor_y_ + 0.005, sp.y + sp.vy * dt);
    sp.z += sp.vz * dt;
    sp.life = std::max(0.0, sp.life - 1.8 * dt);
  }

  if (any_new_split) {
    updateConnectedClusters();
  }
}

void CohesiveFracture3DSolver::updateConnectedClusters() {
  const std::size_t nf = frags_.size();
  std::vector<std::vector<int>> adj(nf);
  for (const auto& ic : ifaces_) {
    if (ic.broken) continue;
    adj[static_cast<std::size_t>(ic.cell_a)].push_back(ic.cell_b);
    adj[static_cast<std::size_t>(ic.cell_b)].push_back(ic.cell_a);
  }

  for (auto& f : frags_) {
    f.cluster_id = -1;
    f.detached = true;
  }

  int next_cluster = 0;
  for (std::size_t i = 0; i < nf; ++i) {
    if (frags_[i].cluster_id >= 0) continue;
    std::vector<int> comp;
    std::queue<int> q;
    frags_[i].cluster_id = next_cluster;
    q.push(static_cast<int>(i));
    bool has_anchor = frags_[i].anchored;
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      comp.push_back(u);
      for (int v : adj[static_cast<std::size_t>(u)]) {
        if (frags_[static_cast<std::size_t>(v)].cluster_id < 0) {
          frags_[static_cast<std::size_t>(v)].cluster_id = next_cluster;
          if (frags_[static_cast<std::size_t>(v)].anchored) has_anchor = true;
          q.push(v);
        }
      }
    }
    for (int id : comp) {
      frags_[static_cast<std::size_t>(id)].detached = !has_anchor;
    }
    ++next_cluster;
  }
  summary_.connected_clusters = next_cluster;
}

CohesiveFracture3DSummary CohesiveFracture3DSolver::step(double dt_s) {
  const double target = std::clamp(dt_s, 1e-4, 0.032);
  constexpr int kSubsteps = 16;
  const double sub_dt = target / static_cast<double>(kSubsteps);
  for (int s = 0; s < kSubsteps; ++s) {
    stepSub(sub_dt);
    time_s_ += sub_dt;
  }
  refreshSummary();
  return summary_;
}

void CohesiveFracture3DSolver::refreshSummary() {
  CohesiveFracture3DSummary s{};
  s.sim_time_s = time_s_;
  s.fragment_count = static_cast<int>(frags_.size());
  s.total_interfaces = static_cast<int>(ifaces_.size());
  s.connected_clusters = summary_.connected_clusters;
  s.floor_contacts = last_floor_contacts_;
  s.shard_contacts = last_shard_contacts_;

  for (const auto& ic : ifaces_) {
    if (ic.broken) {
      ++s.broken_interfaces;
      s.crack_area_cm2 += 2.0 * ic.face_area_m2 * 1.0e4;  // Both newly exposed faces!
    } else if (ic.damage > 0.05) {
      ++s.softening_interfaces;
    }
  }
  for (const auto& f : frags_) {
    if (f.detached) ++s.detached_fragments;
    const double spd2 = f.vx * f.vx + f.vy * f.vy + f.vz * f.vz;
    const double spd = std::sqrt(spd2);
    s.max_fragment_speed_m_s = std::max(s.max_fragment_speed_m_s, spd);
    s.kinetic_energy_j += 0.5 * f.mass_kg * spd2;
  }
  summary_ = s;
}

}  // namespace ms

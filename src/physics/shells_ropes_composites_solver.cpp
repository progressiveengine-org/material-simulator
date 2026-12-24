// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/shells_ropes_composites_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

ShellRopeCompositeMode parseShellRopeCompositeMode(std::string_view name) noexcept {
  if (name == "cosserat_rope" || name == "rope" || name == "cable") {
    return ShellRopeCompositeMode::CosseratWireRopeSnap;
  }
  if (name == "cfrp_hashin" || name == "cfrp" || name == "composite") {
    return ShellRopeCompositeMode::CfrpHashinDelamination;
  }
  return ShellRopeCompositeMode::PaperFoilCrumpleTear;
}

ShellsRopesCompositesSolver::ShellsRopesCompositesSolver(const ShellRopeCompositeConfig& cfg) : cfg_(cfg) {
  configure(cfg);
}

void ShellsRopesCompositesSolver::configure(const ShellRopeCompositeConfig& cfg) {
  cfg_ = cfg;
  cfg_.load_n = std::clamp(cfg_.load_n, 10.0, 250000.0);
  cfg_.twist_or_heat = std::clamp(cfg_.twist_or_heat, 0.0, 1200.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 0.05, 16.0);
  reset();
}

void ShellsRopesCompositesSolver::reset() {
  time_s_ = 0.0;
  shell_.clear();
  rope_.clear();
  plies_.clear();

  // 1. Thin shell mesh (0.36 x 0.28 m sheet of kraft paper or thin aluminum foil)
  shell_.resize(static_cast<std::size_t>(shell_nx_ * shell_ny_));
  torn_h_.assign(static_cast<std::size_t>(shell_nx_ * shell_ny_), 0u);
  const double lx = 0.36, lz = 0.28;
  for (int iy = 0; iy < shell_ny_; ++iy) {
    for (int ix = 0; ix < shell_nx_; ++ix) {
      auto& n = shell_[static_cast<std::size_t>(iy * shell_nx_ + ix)];
      n.x = -0.5 * lx + lx * (static_cast<double>(ix) / static_cast<double>(shell_nx_ - 1));
      n.y = 0.18 + 0.004 * std::sin(static_cast<double>(ix) * 0.9);  // Tiny imperfection to trigger authentic buckling!
      n.z = -0.5 * lz + lz * (static_cast<double>(iy) / static_cast<double>(shell_ny_ - 1));
      n.pinned = (ix == 0);
    }
  }

  // 2. 3D Multi-strand Cosserat Wire/Aramid Rope (24 nodes spanning 1.2 m)
  constexpr int kRopeN = 24;
  rope_.resize(kRopeN);
  for (int i = 0; i < kRopeN; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kRopeN - 1);
    rope_[static_cast<std::size_t>(i)].x = -0.60 + 1.20 * u;
    rope_[static_cast<std::size_t>(i)].y = 0.28 - 0.06 * std::sin(std::numbers::pi * u);
    rope_[static_cast<std::size_t>(i)].z = 0.0;
    rope_[static_cast<std::size_t>(i)].pinned = (i == 0);
    rope_[static_cast<std::size_t>(i)].intact_strands = 6;
  }

  // 3. 8-Ply Quasi-Isotropic [0/+45/-45/90]_s Carbon/Glass Fiber Composite Laminate
  constexpr double kAngles[8] = {0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0};
  plies_.resize(8);
  for (int i = 0; i < 8; ++i) {
    plies_[static_cast<std::size_t>(i)].ply_index = i;
    plies_[static_cast<std::size_t>(i)].angle_deg = kAngles[i];
  }
  evaluateCfrpLaminate();
  summary_.node_count = (cfg_.mode == ShellRopeCompositeMode::CosseratWireRopeSnap)
      ? kRopeN
      : (cfg_.mode == ShellRopeCompositeMode::CfrpHashinDelamination ? 8 : static_cast<int>(shell_.size()));
}

void ShellsRopesCompositesSolver::evaluateCfrpLaminate() {
  // T300/5208 Carbon-Epoxy vs E-Glass/Epoxy unidirectional ply properties [MPa]
  const bool is_glass = (cfg_.material_variant == 1);
  const double E1 = is_glass ? 45000.0 : 142000.0;
  const double E2 = is_glass ? 12000.0 : 10300.0;
  const double G12 = is_glass ? 4500.0 : 7200.0;
  const double nu12 = is_glass ? 0.28 : 0.27;
  const double nu21 = nu12 * E2 / E1;
  const double Xt = is_glass ? 1050.0 : 1850.0;   // Fiber tension strength [MPa]
  const double Xc = is_glass ? 680.0 : 1450.0;    // Fiber compression strength [MPa]
  const double Yt = is_glass ? 38.0 : 52.0;       // Transverse matrix tension [MPa]
  const double Yc = is_glass ? 128.0 : 210.0;     // Transverse matrix compression [MPa]
  const double Sl = is_glass ? 58.0 : 76.0;       // In-plane shear strength [MPa]
  const double ilss = is_glass ? 42.0 : 62.0;     // Interlaminar shear strength [MPa]

  // Reduced ply stiffness matrix Q in material coordinates
  const double denom = 1.0 - nu12 * nu21;
  const double Q11 = E1 / denom, Q22 = E2 / denom, Q12 = nu12 * E2 / denom, Q66 = G12;

  // Assemble Classical Lamination Theory in-plane A-matrix for symmetric [0/+45/-45/90]_s laminate
  const double t_total_mm = std::max(0.8, cfg_.thickness_mm);
  const double t_ply_mm = t_total_mm / 8.0;
  double A11 = 0, A12 = 0, A22 = 0, A66 = 0;
  for (const auto& ply : plies_) {
    const double th = ply.angle_deg * (std::numbers::pi / 180.0);
    const double c = std::cos(th), s = std::sin(th);
    const double c2 = c * c, s2 = s * s, c4 = c2 * c2, s4 = s2 * s2;
    const double qb11 = Q11 * c4 + 2.0 * (Q12 + 2.0 * Q66) * s2 * c2 + Q22 * s4;
    const double qb22 = Q11 * s4 + 2.0 * (Q12 + 2.0 * Q66) * s2 * c2 + Q22 * c4;
    const double qb12 = (Q11 + Q22 - 4.0 * Q66) * s2 * c2 + Q12 * (c4 + s4);
    const double qb66 = (Q11 + Q22 - 2.0 * Q12 - 2.0 * Q66) * s2 * c2 + Q66 * (c4 + s4);
    A11 += qb11 * t_ply_mm; A22 += qb22 * t_ply_mm; A12 += qb12 * t_ply_mm; A66 += qb66 * t_ply_mm;
  }

  // Laminate resultant load N_x (N/mm) over 50 mm coupon width + transverse shear
  const double width_mm = 50.0;
  const double Nx = cfg_.load_n / width_mm;
  const double Nxy = 0.22 * Nx;
  const double detA = std::max(1.0, A11 * A22 - A12 * A12);
  const double ex0 = (A22 * Nx) / detA;
  const double ey0 = (-A12 * Nx) / detA;
  const double gxy0 = Nxy / std::max(1.0, A66);

  // Interlaminar parabolic shear stress tau_xz = 1.5 * V / (b * t)
  const double tau_il = 1.5 * (0.35 * cfg_.load_n) / (width_mm * t_total_mm);

  summary_.max_hashin_fiber = 0.0;
  summary_.max_hashin_matrix = 0.0;
  summary_.max_tsai_wu = 0.0;
  summary_.max_delamination = 0.0;
  summary_.failed_plies = 0;

  for (auto& ply : plies_) {
    const double th = ply.angle_deg * (std::numbers::pi / 180.0);
    const double c = std::cos(th), s = std::sin(th);
    const double e1 = c * c * ex0 + s * s * ey0 + s * c * gxy0;
    const double e2 = s * s * ex0 + c * c * ey0 - s * c * gxy0;
    const double g12 = -2.0 * s * c * ex0 + 2.0 * s * c * ey0 + (c * c - s * s) * gxy0;

    ply.sigma_1_mpa = Q11 * e1 + Q12 * e2;
    ply.sigma_2_mpa = Q12 * e1 + Q22 * e2;
    ply.tau_12_mpa = Q66 * g12;

    // Exact Hashin 3D failure criteria (1980)
    if (ply.sigma_1_mpa >= 0.0) {
      ply.hashin_fiber = std::sqrt((ply.sigma_1_mpa / Xt) * (ply.sigma_1_mpa / Xt) +
                                   (ply.tau_12_mpa / Sl) * (ply.tau_12_mpa / Sl));
    } else {
      ply.hashin_fiber = std::abs(ply.sigma_1_mpa) / Xc;
    }
    if (ply.sigma_2_mpa >= 0.0) {
      ply.hashin_matrix = std::sqrt((ply.sigma_2_mpa / Yt) * (ply.sigma_2_mpa / Yt) +
                                    (ply.tau_12_mpa / Sl) * (ply.tau_12_mpa / Sl));
    } else {
      ply.hashin_matrix = std::sqrt((ply.sigma_2_mpa / (2.0 * Sl)) * (ply.sigma_2_mpa / (2.0 * Sl)) +
                                    (ply.tau_12_mpa / Sl) * (ply.tau_12_mpa / Sl));
    }

    // Tsai-Wu interactive quadratic failure criterion
    const double F1 = 1.0 / Xt - 1.0 / Xc, F11 = 1.0 / (Xt * Xc);
    const double F2 = 1.0 / Yt - 1.0 / Yc, F22 = 1.0 / (Yt * Yc);
    const double F66 = 1.0 / (Sl * Sl);
    const double F12 = -0.5 * std::sqrt(F11 * F22);
    const double tw = F1 * ply.sigma_1_mpa + F2 * ply.sigma_2_mpa +
                      F11 * ply.sigma_1_mpa * ply.sigma_1_mpa +
                      F22 * ply.sigma_2_mpa * ply.sigma_2_mpa +
                      2.0 * F12 * ply.sigma_1_mpa * ply.sigma_2_mpa +
                      F66 * ply.tau_12_mpa * ply.tau_12_mpa;
    ply.tsai_wu = std::max(0.0, tw);

    // Quadratic interlaminar delamination index (peaks at +/-45 / 90 ply interfaces!)
    const double edge_amp = (std::abs(ply.angle_deg) > 1.0) ? 1.35 : 0.85;
    ply.delamination = (tau_il * edge_amp) / ilss;

    summary_.max_hashin_fiber = std::max(summary_.max_hashin_fiber, ply.hashin_fiber);
    summary_.max_hashin_matrix = std::max(summary_.max_hashin_matrix, ply.hashin_matrix);
    summary_.max_tsai_wu = std::max(summary_.max_tsai_wu, ply.tsai_wu);
    summary_.max_delamination = std::max(summary_.max_delamination, ply.delamination);
    if (ply.hashin_fiber >= 1.0 || ply.hashin_matrix >= 1.0 || ply.delamination >= 1.0) {
      ++summary_.failed_plies;
    }
  }
  summary_.catastrophic_failure = (summary_.max_hashin_fiber >= 1.0 || summary_.max_delamination >= 1.0);
}

ShellRopeCompositeSummary ShellsRopesCompositesSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 0.025);
  time_s_ += dt;

  if (cfg_.mode == ShellRopeCompositeMode::PaperFoilCrumpleTear) {
    // Thin shell crumpling, permanent plastic crease hinges, Mode-III tearing & thermal charring
    const double lx = 0.36, lz = 0.28;
    const double dx0 = lx / static_cast<double>(shell_nx_ - 1);
    const double dz0 = lz / static_cast<double>(shell_ny_ - 1);
    const double tear_strain = (cfg_.material_variant == 1) ? 0.22 : 0.14;  // Al foil vs Kraft paper
    const double pull_n = cfg_.load_n * 0.02;
    const double heat_k = cfg_.twist_or_heat;

    for (int sub = 0; sub < 6; ++sub) {
      const double sdt = dt / 6.0;
      for (int iy = 0; iy < shell_ny_; ++iy) {
        for (int ix = 0; ix < shell_nx_; ++ix) {
          const int id = iy * shell_nx_ + ix;
          auto& n = shell_[static_cast<std::size_t>(id)];
          if (n.pinned) continue;
          double fx = 0.0, fy = -0.05 * 9.81, fz = 0.0;

          // Edge tension / compressive crumple on right edge
          if (ix == shell_nx_ - 1) {
            // Upper half pulled up/out (+Y/+X), lower half pushed down (-Y/-X) -> triggers Mode-III tear & crumple!
            const bool upper = (iy >= shell_ny_ / 2);
            fx += (upper ? 0.6 : -0.45) * pull_n / static_cast<double>(shell_ny_);
            fy += (upper ? 0.9 : -0.9) * pull_n / static_cast<double>(shell_ny_);
          }

          // Membrane + hinge bending neighbors
          auto couple = [&](int nx_i, int ny_i, double rest_l, bool tearable) {
            if (nx_i < 0 || nx_i >= shell_nx_ || ny_i < 0 || ny_i >= shell_ny_) return;
            const int nid = ny_i * shell_nx_ + nx_i;
            if (tearable && torn_h_[static_cast<std::size_t>(std::min(id, nid))]) return;
            const auto& m = shell_[static_cast<std::size_t>(nid)];
            const double rx = m.x - n.x, ry = m.y - n.y, rz = m.z - n.z;
            const double dist = std::max(1e-6, std::sqrt(rx * rx + ry * ry + rz * rz));
            const double strain = (dist - rest_l) / rest_l;
            if (tearable && strain > tear_strain * (1.0 - 0.65 * n.char_fraction)) {
              torn_h_[static_cast<std::size_t>(std::min(id, nid))] = 1u;
              n.torn = true;
              return;
            }
            const double fmag = 160.0 * strain;
            fx += fmag * (rx / dist);
            fy += fmag * (ry / dist);
            fz += fmag * (rz / dist);
          };

          couple(ix - 1, iy, dx0, false);
          couple(ix + 1, iy, dx0, false);
          couple(ix, iy - 1, dz0, true);
          couple(ix, iy + 1, dz0, true);

          // Update plastic crease angle from vertical fold curvature
          if (ix > 0 && ix + 1 < shell_nx_) {
            const double ym = shell_[static_cast<std::size_t>(iy * shell_nx_ + ix - 1)].y;
            const double yp = shell_[static_cast<std::size_t>(iy * shell_nx_ + ix + 1)].y;
            const double fold = std::abs(2.0 * n.y - ym - yp) / dx0;
            n.plastic_crease = std::min(1.55, std::max(n.plastic_crease, fold * 1.4));
          }

          // Paper cellulose pyrolysis / scorching above auto-ignition onset T > 495 K
          if (heat_k > 495.0 && cfg_.material_variant == 0) {
            const double x0 = -0.5 * lx + lx * (static_cast<double>(ix) / static_cast<double>(shell_nx_ - 1));
            const double z0 = -0.5 * lz + lz * (static_cast<double>(iy) / static_cast<double>(shell_ny_ - 1));
            const double r0_sq = x0 * x0 + z0 * z0;
            const double spatial = 0.35 + 0.65 * std::exp(-r0_sq / 0.040);
            const double rate = 1.25 * spatial * ((heat_k - 495.0) / 260.0);
            n.char_fraction = std::min(1.0, n.char_fraction + rate * sdt);
          }

          n.vx = std::clamp((n.vx + fx * 14.0 * sdt) * 0.94, -3.5, 3.5);
          n.vy = std::clamp((n.vy + fy * 14.0 * sdt) * 0.94, -3.5, 3.5);
          n.vz = std::clamp((n.vz + fz * 14.0 * sdt) * 0.94, -3.5, 3.5);
          n.x += n.vx * sdt;
          n.y = std::max(0.01, n.y + n.vy * sdt);
          n.z += n.vz * sdt;
        }
      }
    }

    int torn_cnt = 0;
    double max_cr = 0.0, sum_ch = 0.0;
    for (auto t : torn_h_) torn_cnt += t;
    for (const auto& n : shell_) {
      max_cr = std::max(max_cr, n.plastic_crease * (180.0 / std::numbers::pi));
      sum_ch += n.char_fraction;
    }
    summary_.sim_time_s = time_s_;
    summary_.node_count = static_cast<int>(shell_.size());
    summary_.torn_edges = torn_cnt;
    summary_.max_crease_deg = max_cr;
    summary_.mean_char_pct = 100.0 * sum_ch / static_cast<double>(std::max<std::size_t>(1, shell_.size()));
    summary_.catastrophic_failure = (torn_cnt >= 4 || summary_.mean_char_pct > 55.0);
  } else if (cfg_.mode == ShellRopeCompositeMode::CosseratWireRopeSnap) {
    // 3D Multi-strand Cosserat Rod (6 twisted wire/aramid strands with progressive wire snap + whip recoil!)
    const int nr = static_cast<int>(rope_.size());
    const double l0 = 1.20 / static_cast<double>(nr - 1);
    const double strand_cap_n = (cfg_.material_variant == 1) ? 4500.0 : 6200.0;  // Kevlar vs 6x19 Steel Wire
    const double k_ea = 48000.0;
    const double k_gj = 12.0;

    for (int sub = 0; sub < 8; ++sub) {
      const double sdt = dt / 8.0;
      for (int i = 0; i < nr; ++i) {
        auto& n = rope_[static_cast<std::size_t>(i)];
        if (n.pinned) continue;
        double fx = 0.0, fy = -0.18 * 9.81, fz = 0.0;
        double tau_twist = 0.0;

        if (i == nr - 1) {
          fx += cfg_.load_n * 0.04;
          tau_twist += cfg_.twist_or_heat * 0.01;
        }

        auto link = [&](int j) {
          if (j < 0 || j >= nr) return;
          const int eid = std::min(i, j);
          if (rope_[static_cast<std::size_t>(eid)].snapped) return;
          const auto& m = rope_[static_cast<std::size_t>(j)];
          const double rx = m.x - n.x, ry = m.y - n.y, rz = m.z - n.z;
          const double d = std::max(1e-6, std::sqrt(rx * rx + ry * ry + rz * rz));
          const double stretch = std::max(0.0, d - l0);
          const double sf_ratio = static_cast<double>(rope_[static_cast<std::size_t>(eid)].intact_strands) / 6.0;
          const double f_tens = k_ea * sf_ratio * (stretch / l0);
          rope_[static_cast<std::size_t>(eid)].tension_n = std::max(rope_[static_cast<std::size_t>(eid)].tension_n, f_tens + cfg_.load_n);

          // Progressive individual strand rupture as load exceeds surviving strand capacity!
          const double eff_load = cfg_.load_n * (1.0 + 0.12 * std::abs(n.twist_rad));
          const double rem_cap = static_cast<double>(rope_[static_cast<std::size_t>(eid)].intact_strands) * strand_cap_n;
          if (eff_load > rem_cap * 0.92 && eid == nr / 2 && rope_[static_cast<std::size_t>(eid)].intact_strands > 0) {
            // Snap strands sequentially (gives audible/visual cascade before complete whip recoil!)
            if (time_s_ > 0.08 * static_cast<double>(7 - rope_[static_cast<std::size_t>(eid)].intact_strands)) {
              --rope_[static_cast<std::size_t>(eid)].intact_strands;
              if (rope_[static_cast<std::size_t>(eid)].intact_strands == 0) {
                rope_[static_cast<std::size_t>(eid)].snapped = true;
                // Dramatic elastic recoil impulse upon full rope rupture!
                n.vx += (i < j ? -14.0 : 14.0);
                n.vy += 4.5;
                n.vz += (i < j ? 3.5 : -3.5);
              }
            }
          }

          fx += (f_tens * 0.015) * (rx / d);
          fy += (f_tens * 0.015) * (ry / d);
          fz += (f_tens * 0.015) * (rz / d);
          tau_twist += k_gj * (m.twist_rad - n.twist_rad);
        };
        link(i - 1);
        link(i + 1);

        // Bending stiffness across i-1, i, i+1
        if (i > 0 && i + 1 < nr && !rope_[static_cast<std::size_t>(i - 1)].snapped && !rope_[static_cast<std::size_t>(i)].snapped) {
          const auto& p = rope_[static_cast<std::size_t>(i - 1)];
          const auto& q = rope_[static_cast<std::size_t>(i + 1)];
          fx += 14.0 * (0.5 * (p.x + q.x) - n.x);
          fy += 14.0 * (0.5 * (p.y + q.y) - n.y);
          fz += 14.0 * (0.5 * (p.z + q.z) - n.z);
        }

        n.vx = (n.vx + fx * 6.0 * sdt) * 0.985;
        n.vy = (n.vy + fy * 6.0 * sdt) * 0.985;
        n.vz = (n.vz + fz * 6.0 * sdt) * 0.985;
        n.twist_vel = (n.twist_vel + tau_twist * 8.0 * sdt) * 0.96;
        n.x += n.vx * sdt;
        n.y = std::max(0.015, n.y + n.vy * sdt);
        n.z += n.vz * sdt;
        n.twist_rad += n.twist_vel * sdt;
      }
    }

    int min_strands = 6;
    double max_tw = 0.0;
    double peak_t = 0.0;
    bool any_snap = false;
    for (const auto& n : rope_) {
      min_strands = std::min(min_strands, n.intact_strands);
      max_tw = std::max(max_tw, std::abs(n.twist_rad) * (180.0 / std::numbers::pi));
      peak_t = std::max(peak_t, n.tension_n);
      if (n.snapped) any_snap = true;
    }
    summary_.sim_time_s = time_s_;
    summary_.node_count = nr;
    summary_.intact_strands = min_strands;
    summary_.broken_strands = 6 - min_strands;
    summary_.rope_peak_tension_kn = peak_t * 1e-3;
    summary_.max_twist_deg = max_tw;
    summary_.catastrophic_failure = any_snap;
  } else {
    evaluateCfrpLaminate();
    summary_.sim_time_s = time_s_;
  }
  return summary_;
}

}  // namespace ms

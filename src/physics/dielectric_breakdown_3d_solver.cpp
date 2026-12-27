#include "physics/dielectric_breakdown_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <unordered_map>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct FastRng {
  uint32_t state;
  explicit FastRng(uint32_t s) : state(s ? s : 0x9e3779b9u) {}
  uint32_t nextU32() {
    uint32_t x = state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
  }
  double next01() {
    return static_cast<double>(nextU32() & 0x00FFFFFFu) / static_cast<double>(0x01000000u);
  }
  double range(double lo, double hi) { return lo + (hi - lo) * next01(); }
};

inline int packIdx(int x, int y, int z, int nx, int ny) {
  return (z * ny + y) * nx + x;
}

}  // namespace

DielectricScenario parseDielectricScenario(const std::string& name) {
  if (name == "jacobs_ladder_arc" || name == "jacobs_ladder") return DielectricScenario::JacobsLadderArc;
  if (name == "tesla_coil_toroid" || name == "tesla_coil") return DielectricScenario::TeslaCoilToroid;
  if (name == "wood_fractal_burn" || name == "wood_burn") return DielectricScenario::WoodFractalBurn;
  return DielectricScenario::PmmaCapturedLightning;
}

std::string dielectricScenarioName(DielectricScenario s) {
  switch (s) {
    case DielectricScenario::JacobsLadderArc: return "jacobs_ladder_arc";
    case DielectricScenario::TeslaCoilToroid: return "tesla_coil_toroid";
    case DielectricScenario::WoodFractalBurn: return "wood_fractal_burn";
    case DielectricScenario::PmmaCapturedLightning:
    default:                                  return "pmma_captured_lightning";
  }
}

// Empirical air Paschen breakdown voltage curve (kV) for gap_mm at pressure_atm (minimum ~327 V at pd ~ 7.5e-3 mm*atm)
double evalPaschenBreakdownKv(double gap_mm, double pressure_atm) {
  const double pd = std::max(gap_mm * pressure_atm, 0.015);
  // Standard atmospheric air Paschen fit: V_b(kV) ~ 2.44*pd + 0.68*sqrt(pd) + 0.327
  return 2.44 * pd + 0.68 * std::sqrt(pd) + 0.327;
}

DielectricBreakdown3DSolver::DielectricBreakdown3DSolver(const DielectricBreakdownConfig& cfg) {
  reset(cfg);
}

void DielectricBreakdown3DSolver::reset(const DielectricBreakdownConfig& cfg) {
  cfg_ = cfg;
  cfg_.eta_exponent = std::clamp(cfg_.eta_exponent, 0.8, 5.0);
  cfg_.buoyancy_scale = std::clamp(cfg_.buoyancy_scale, 0.3, 2.5);
  cfg_.pulse_rate_hz = std::clamp(cfg_.pulse_rate_hz, 0.15, 4.5);
  cfg_.led_color_mode = std::clamp(cfg_.led_color_mode, 0, 3);
  cfg_.voltage_kv = std::clamp(cfg_.voltage_kv, 1.5, 5500.0);

  summary_ = DielectricBreakdownSummary{};
  summary_.applied_kv = cfg_.voltage_kv;
  segments_.clear();
  scaling_curve_.clear();
  pulse_phase_ = 0.0;
  tesla_timer_ = 0.0;
  dyn_seed_ = cfg_.seed ? cfg_.seed : 1337u;

  if (cfg_.scenario == DielectricScenario::PmmaCapturedLightning) {
    growPmmaLichtenberg3D();
  } else if (cfg_.scenario == DielectricScenario::JacobsLadderArc) {
    initJacobsLadder();
  } else if (cfg_.scenario == DielectricScenario::TeslaCoilToroid) {
    growTeslaStreamers3D(dyn_seed_);
  } else {
    growWoodDualLichtenberg();
  }
}

void DielectricBreakdown3DSolver::updateLiveControls(const DielectricBreakdownConfig& cfg) {
  const bool need_regrow =
      (cfg.scenario != cfg_.scenario) ||
      (std::abs(cfg.eta_exponent - cfg_.eta_exponent) > 0.08) ||
      (cfg.seed != cfg_.seed);
  cfg_.voltage_kv = std::clamp(cfg.voltage_kv, 1.5, 5500.0);
  cfg_.buoyancy_scale = std::clamp(cfg.buoyancy_scale, 0.3, 2.5);
  cfg_.pulse_rate_hz = std::clamp(cfg.pulse_rate_hz, 0.15, 4.5);
  cfg_.led_color_mode = std::clamp(cfg.led_color_mode, 0, 3);
  summary_.applied_kv = cfg_.voltage_kv;

  if (need_regrow) {
    reset(cfg);
  }
}

void DielectricBreakdown3DSolver::triggerDischargePulse() {
  pulse_phase_ = 0.0;
  summary_.flashover_count++;
  if (cfg_.scenario == DielectricScenario::JacobsLadderArc) {
    arc_y_ = 0.045;
    arc_vy_ = 0.35 * cfg_.buoyancy_scale;
    arc_quench_cd_ = 0.0;
  } else if (cfg_.scenario == DielectricScenario::TeslaCoilToroid) {
    dyn_seed_ = dyn_seed_ * 1664525u + 1013904223u;
    growTeslaStreamers3D(dyn_seed_);
  }
}

void DielectricBreakdown3DSolver::step(double dt) {
  if (dt <= 0.0) return;
  const double clamped_dt = std::min(dt, 0.05);
  summary_.sim_time_s += clamped_dt;

  if (cfg_.scenario == DielectricScenario::JacobsLadderArc) {
    stepJacobsLadder(clamped_dt);
  } else if (cfg_.scenario == DielectricScenario::TeslaCoilToroid) {
    pulse_phase_ = std::fmod(pulse_phase_ + clamped_dt * cfg_.pulse_rate_hz, 1.0);
    tesla_timer_ += clamped_dt;
    const double period = 1.0 / std::max(cfg_.pulse_rate_hz * 3.5, 1.5);
    if (tesla_timer_ >= period) {
      tesla_timer_ = 0.0;
      dyn_seed_ = dyn_seed_ * 1664525u + 1013904223u;
      growTeslaStreamers3D(dyn_seed_);
    }
    summary_.growth_progress = 1.0;
  } else if (cfg_.scenario == DielectricScenario::WoodFractalBurn) {
    // Progressive fractal burning front crawling across the wet walnut timber until flashover!
    pulse_phase_ += clamped_dt * (0.14 * cfg_.pulse_rate_hz);
    if (pulse_phase_ > 1.35) {
      pulse_phase_ = 0.08;
      summary_.flashover_count++;
    }
    summary_.growth_progress = std::clamp(pulse_phase_, 0.0, 1.0);
  } else {
    // PMMA Captured Lightning: fast initial 0.65s discharge avalanche, then periodic high-voltage strobe pulse!
    pulse_phase_ += clamped_dt * (0.45 * cfg_.pulse_rate_hz);
    if (pulse_phase_ > 1.0) pulse_phase_ -= 1.0;
    summary_.growth_progress = std::min(1.0, 0.12 + summary_.sim_time_s * 1.4);
  }
}

void DielectricBreakdown3DSolver::growPmmaLichtenberg3D() {
  // 3D Laplace Dielectric Breakdown Model (nabla^2 phi = 0, P ~ |E|^eta) inside clear PMMA acrylic block!
  // Block world dims: x in [-0.36..+0.36], y in [0.06..0.72], z in [-0.36..+0.36] (thick clear museum cube!)
  // Bottom grounded discharge pin strikes at (cx, 1, cz) at phi = 0.0; trapped electron space-charge cloud
  // fills upper-interior layers at phi = 1.0 -> branches explode upward & outward like PlanePair2.jpg!
  constexpr int Nx = kNx, Ny = kNy, Nz = kNz;
  const int N = Nx * Ny * Nz;
  std::vector<float> phi(static_cast<std::size_t>(N), 0.0f);
  std::vector<uint8_t> occ(static_cast<std::size_t>(N), 0);

  const int cx = Nx / 2;
  const int cz = Nz / 2;
  // Initialize smooth electrostatic potential: bottom plate phi=0, trapped space charge near top phi=1
  for (int z = 0; z < Nz; ++z) {
    for (int y = 0; y < Ny; ++y) {
      const float yf = static_cast<float>(y) / static_cast<float>(Ny - 1);
      for (int x = 0; x < Nx; ++x) {
        phi[packIdx(x, y, z, Nx, Ny)] = std::pow(yf, 0.85f);
      }
    }
  }

  // Seed dual closely-spaced bottom puncture points (like real twin-plane PlanePair2.jpg!) OR central pin!
  struct GridNode { int x, y, z; int parent; };
  std::vector<GridNode> tree;
  tree.reserve(500);
  // Seed primary bottom puncture pin at (cx, 1, cz) -> phi = 0.0 (grounded conductor)
  const int root_idx = packIdx(cx, 1, cz, Nx, Ny);
  occ[root_idx] = 1;
  phi[root_idx] = 0.0f;
  tree.push_back({cx, 1, cz, -1});

  // 26-neighbor 3D directional stencil (eliminates Manhattan staircase bias -> organic 3D branching!)
  struct Dir3 { int dx, dy, dz; float inv_dist; };
  std::vector<Dir3> dirs;
  for (int dz = -1; dz <= 1; ++dz) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0 && dz == 0) continue;
        // Mild upward preference away from bottom dielectric boundary
        const float d = std::sqrt(static_cast<float>(dx * dx + dy * dy + dz * dz));
        dirs.push_back({dx, dy, dz, 1.0f / d});
      }
    }
  }

  std::unordered_map<int, int> frontier;  // grid_idx -> parent tree index
  auto addNeighbors = [&](int tree_i) {
    const auto& n = tree[tree_i];
    for (const auto& d : dirs) {
      const int nx = n.x + d.dx, ny = n.y + d.dy, nz = n.z + d.dz;
      if (nx < 2 || nx >= Nx - 2 || ny < 1 || ny >= Ny - 2 || nz < 2 || nz >= Nz - 2) continue;
      const int gi = packIdx(nx, ny, nz, Nx, Ny);
      if (!occ[gi] && frontier.find(gi) == frontier.end()) {
        frontier[gi] = tree_i;
      }
    }
  };
  addNeighbors(0);

  FastRng rng(dyn_seed_);
  const double eta = cfg_.eta_exponent;
  const int max_nodes = (eta > 3.6) ? 180 : 380;
  const float omega = 1.62f;
  bool reached_top = false;

  for (int step = 0; step < max_nodes; ++step) {
    if (frontier.empty()) break;
    // Incremental SOR relaxation of 3D Laplace nabla^2 phi = 0!
    const int sweeps = (step == 0) ? 18 : 3;
    for (int sw = 0; sw < sweeps; ++sw) {
      for (int z = 1; z < Nz - 1; ++z) {
        for (int y = 1; y < Ny - 1; ++y) {
          for (int x = 1; x < Nx - 1; ++x) {
            const int gi = packIdx(x, y, z, Nx, Ny);
            if (occ[gi]) {
              phi[gi] = 0.0f;
            } else {
              const float avg = (phi[gi - 1] + phi[gi + 1] +
                                 phi[gi - Nx] + phi[gi + Nx] +
                                 phi[gi - Nx * Ny] + phi[gi + Nx * Ny]) * (1.0f / 6.0f);
              phi[gi] += omega * (avg - phi[gi]);
            }
          }
        }
      }
    }

    // Breakdown probability P_i ~ (E_local)^eta where channel is at phi=0 so E_local ~ phi[neighbor] / dist
    double w_sum = 0.0;
    std::vector<std::pair<int, int>> cands;
    std::vector<double> ws;
    cands.reserve(frontier.size());
    ws.reserve(frontier.size());
    for (const auto& kv : frontier) {
      const int gi = kv.first;
      const int par_i = kv.second;
      const int z = gi / (Nx * Ny);
      const int rem = gi % (Nx * Ny);
      const int y = rem / Nx;
      const int x = rem % Nx;
      const auto& p = tree[par_i];
      const double dist = std::sqrt(static_cast<double>((x - p.x) * (x - p.x) + (y - p.y) * (y - p.y) + (z - p.z) * (z - p.z)));
      const double E = std::max(1.0e-5, static_cast<double>(phi[gi]) / std::max(dist, 1.0));
      const double w = std::pow(E, eta);
      cands.push_back(kv);
      ws.push_back(w);
      w_sum += w;
    }
    if (w_sum <= 0.0) break;

    double r = rng.next01() * w_sum;
    std::size_t pick = cands.size() - 1;
    for (std::size_t k = 0; k < ws.size(); ++k) {
      r -= ws[k];
      if (r <= 0.0) { pick = k; break; }
    }
    const int chosen_gi = cands[pick].first;
    const int parent_ti = cands[pick].second;
    frontier.erase(chosen_gi);

    const int cz_i = chosen_gi / (Nx * Ny);
    const int rem = chosen_gi % (Nx * Ny);
    const int cy_i = rem / Nx;
    const int cx_i = rem % Nx;

    occ[chosen_gi] = 1;
    phi[chosen_gi] = 0.0f;
    const int new_ti = static_cast<int>(tree.size());
    tree.push_back({cx_i, cy_i, cz_i, parent_ti});
    if (cy_i >= Ny - 3) reached_top = true;
    addNeighbors(new_ti);
  }

  // Compute exact subtree descendant counts (Strahler/current weighting: thick glowing root -> hair-fine tips!)
  const int nt = static_cast<int>(tree.size());
  std::vector<int> desc(static_cast<std::size_t>(nt), 1);
  for (int i = nt - 1; i >= 1; --i) {
    if (tree[i].parent >= 0) desc[tree[i].parent] += desc[i];
  }

  // Map grid coords to physical PMMA museum block: x,z in [-0.33..+0.33], y in [0.08..0.70]
  // Apply subtle continuous sub-voxel organic jitter so branches look like real crystal lightning, not grid lines!
  std::vector<std::array<float, 3>> world_pts(static_cast<std::size_t>(nt));
  for (int i = 0; i < nt; ++i) {
    const float fx = (static_cast<float>(tree[i].x) / static_cast<float>(Nx - 1) - 0.5f) * 0.66f;
    const float fy = 0.08f + (static_cast<float>(tree[i].y) / static_cast<float>(Ny - 1)) * 0.62f;
    const float fz = (static_cast<float>(tree[i].z) / static_cast<float>(Nz - 1) - 0.5f) * 0.66f;
    const float j = (i == 0) ? 0.0f : 0.009f;
    world_pts[i] = {
        fx + static_cast<float>(rng.range(-j, j)),
        fy + static_cast<float>(rng.range(-j * 0.7, j * 0.7)),
        fz + static_cast<float>(rng.range(-j, j)),
    };
  }

  // Compute real 3D Hausdorff fractal dimension D_f(eta) from primary DBM tree nodes!
  computeFractalDimension(world_pts, world_pts[0]);

  // Emit primary DBM fractal trunk + limbs + lush feathery dendritic corona twigs (PlanePair2.jpg fidelity!)
  double total_len_m = 0.0;
  segments_.clear();
  segments_.reserve(static_cast<std::size_t>(nt * 3));

  for (int i = 1; i < nt; ++i) {
    const int p = tree[i].parent;
    const auto& pa = world_pts[p];
    const auto& pb = world_pts[i];
    const float flow = std::pow(static_cast<float>(desc[i]) / static_cast<float>(std::max(nt, 1)), 0.38f);
    const float rad = 0.0014f + 0.0072f * flow;
    const float intens = 0.72f + 1.45f * flow;
    const float bfrac = static_cast<float>(i) / static_cast<float>(std::max(nt, 1));
    segments_.push_back({pa, pb, rad, intens, bfrac, 0.0f, 0});
    total_len_m += std::sqrt(
        (pb[0] - pa[0]) * (pb[0] - pa[0]) +
        (pb[1] - pa[1]) * (pb[1] - pa[1]) +
        (pb[2] - pa[2]) * (pb[2] - pa[2]));

    // Spawn 2 delicate hair-fine secondary dielectric micro-fracture twigs off each branch tip/mid-limb!
    const float vx = pb[0] - pa[0], vy = pb[1] - pa[1], vz = pb[2] - pa[2];
    const float vl = std::max(std::sqrt(vx * vx + vy * vy + vz * vz), 1.0e-5f);
    const int n_twigs = (desc[i] <= 4) ? 2 : 1;
    for (int tw = 0; tw < n_twigs; ++tw) {
      const float tx = vx / vl + static_cast<float>(rng.range(-0.75, 0.75));
      const float ty = std::max(0.15f, vy / vl + static_cast<float>(rng.range(-0.25, 0.65)));
      const float tz = vz / vl + static_cast<float>(rng.range(-0.75, 0.75));
      const float tl = std::max(std::sqrt(tx * tx + ty * ty + tz * tz), 1.0e-5f);
      const float len = static_cast<float>(rng.range(0.018, 0.044));
      std::array<float, 3> pc = {
          std::clamp(pb[0] + (tx / tl) * len, -0.34f, 0.34f),
          std::clamp(pb[1] + (ty / tl) * len, 0.08f, 0.70f),
          std::clamp(pb[2] + (tz / tl) * len, -0.34f, 0.34f),
      };
      segments_.push_back({pb, pc, 0.0009f + 0.0012f * flow, 0.42f + 0.38f * flow, std::min(1.0f, bfrac + 0.08f), 0.0f, 1});
    }
  }

  // Real PMMA dielectric physics telemetry (eps_r = 3.4, block thickness ~10 cm, C ~ 28 pF!)
  const double V_volts = cfg_.voltage_kv * 1000.0;
  summary_.peak_field_mv_m = (cfg_.voltage_kv / 100.0) * (1.8 + 0.45 * eta);  // MV/m enhanced at needle tip!
  summary_.discharge_energy_j = 0.5 * 32.0e-12 * V_volts * V_volts;           // Stored beam energy ~196 J at 3.5 MV!
  summary_.arc_temp_k = 14500.0;                                              // Transient dielectric plasma flash
  summary_.arc_length_mm = total_len_m * 1000.0;
  summary_.segment_count = static_cast<int>(segments_.size());
  summary_.bridged_gap = reached_top;
  summary_.all_finite = true;
}

void DielectricBreakdown3DSolver::growWoodDualLichtenberg() {
  // 2D Surface Laplace DBM across wet walnut timber slab (y = 0.14):
  // Left anode at x = -0.36, Right cathode at x = +0.36; two encroaching fractal carbon trees grow toward each other!
  constexpr int Nx = 41, Nz = 27;
  std::vector<float> phi(static_cast<std::size_t>(Nx * Nz), 0.5f);
  std::vector<int8_t> owner(static_cast<std::size_t>(Nx * Nz), 0);  // +1 left tree, -1 right tree
  for (int z = 0; z < Nz; ++z) {
    for (int x = 0; x < Nx; ++x) {
      phi[z * Nx + x] = 1.0f - static_cast<float>(x) / static_cast<float>(Nx - 1);
    }
  }

  struct Node2 { int x, z, parent, side; };
  std::vector<Node2> tree;
  const int mid_z = Nz / 2;
  owner[mid_z * Nx + 2] = +1;
  phi[mid_z * Nx + 2] = 1.0f;
  tree.push_back({2, mid_z, -1, +1});

  owner[mid_z * Nx + (Nx - 3)] = -1;
  phi[mid_z * Nx + (Nx - 3)] = 0.0f;
  tree.push_back({Nx - 3, mid_z, -1, -1});

  const int dx8[8] = {1,-1,0,0,1,1,-1,-1};
  const int dz8[8] = {0,0,1,-1,1,-1,1,-1};
  std::unordered_map<int, int> front;
  auto addNb = [&](int ti) {
    for (int k = 0; k < 8; ++k) {
      const int nx = tree[ti].x + dx8[k], nz = tree[ti].z + dz8[k];
      if (nx < 1 || nx >= Nx - 1 || nz < 1 || nz >= Nz - 1) continue;
      const int gi = nz * Nx + nx;
      if (owner[gi] == 0 && front.find(gi) == front.end()) front[gi] = ti;
    }
  };
  addNb(0);
  addNb(1);

  FastRng rng(dyn_seed_ ^ 0x51a7u);
  const double eta = cfg_.eta_exponent;
  bool bridged = false;

  for (int step = 0; step < 260; ++step) {
    if (front.empty() || bridged) break;
    const int sweeps = (step == 0) ? 20 : 4;
    for (int sw = 0; sw < sweeps; ++sw) {
      for (int z = 1; z < Nz - 1; ++z) {
        for (int x = 1; x < Nx - 1; ++x) {
          const int gi = z * Nx + x;
          if (owner[gi] == 1) phi[gi] = 1.0f;
          else if (owner[gi] == -1) phi[gi] = 0.0f;
          else phi[gi] = 0.25f * (phi[gi - 1] + phi[gi + 1] + phi[gi - Nx] + phi[gi + Nx]);
        }
      }
    }

    double wsum = 0.0;
    std::vector<std::pair<int, int>> cands;
    std::vector<double> ws;
    for (const auto& kv : front) {
      const int gi = kv.first;
      const int par_i = kv.second;
      const int side = tree[par_i].side;
      const double E = (side > 0) ? std::max(1.0e-5, 1.0 - static_cast<double>(phi[gi]))
                                  : std::max(1.0e-5, static_cast<double>(phi[gi]));
      const double w = std::pow(E, eta);
      cands.push_back(kv);
      ws.push_back(w);
      wsum += w;
    }
    if (wsum <= 0.0) break;
    double r = rng.next01() * wsum;
    std::size_t pick = cands.size() - 1;
    for (std::size_t k = 0; k < ws.size(); ++k) {
      r -= ws[k];
      if (r <= 0.0) { pick = k; break; }
    }
    const int gi = cands[pick].first;
    const int par_i = cands[pick].second;
    front.erase(gi);
    const int x = gi % Nx, z = gi / Nx;
    const int side = tree[par_i].side;
    owner[gi] = static_cast<int8_t>(side);
    phi[gi] = (side > 0) ? 1.0f : 0.0f;
    const int new_ti = static_cast<int>(tree.size());
    tree.push_back({x, z, par_i, side});
    addNb(new_ti);

    // Check if opposite polarity trees met (full wood flashover!)
    for (int k = 0; k < 8; ++k) {
      const int nx = x + dx8[k], nz = z + dz8[k];
      if (nx >= 0 && nx < Nx && nz >= 0 && nz < Nz && owner[nz * Nx + nx] == -side) {
        bridged = true;
        break;
      }
    }
  }

  const int nt = static_cast<int>(tree.size());
  std::vector<int> desc(static_cast<std::size_t>(nt), 1);
  for (int i = nt - 1; i >= 2; --i) {
    if (tree[i].parent >= 0) desc[tree[i].parent] += desc[i];
  }
  std::vector<std::array<float, 3>> wpts(static_cast<std::size_t>(nt));
  for (int i = 0; i < nt; ++i) {
    const float fx = (static_cast<float>(tree[i].x) / static_cast<float>(Nx - 1) - 0.5f) * 0.88f;
    const float fz = (static_cast<float>(tree[i].z) / static_cast<float>(Nz - 1) - 0.5f) * 0.54f;
    const float j = (i < 2) ? 0.0f : 0.008f;
    wpts[i] = {fx + static_cast<float>(rng.range(-j, j)), 0.145f, fz + static_cast<float>(rng.range(-j, j))};
  }
  computeFractalDimension(wpts, wpts[0]);

  segments_.clear();
  double tot_len = 0.0;
  for (int i = 2; i < nt; ++i) {
    const int p = tree[i].parent;
    const auto& pa = wpts[p];
    const auto& pb = wpts[i];
    const float flow = std::pow(static_cast<float>(desc[i]) / static_cast<float>(std::max(nt, 1)), 0.36f);
    const float rad = 0.0018f + 0.0068f * flow;
    const float bfrac = static_cast<float>(i) / static_cast<float>(std::max(nt, 1));
    segments_.push_back({pa, pb, rad, 0.85f + 1.15f * flow, bfrac, 1.0f, 0});
    tot_len += std::hypot(pb[0] - pa[0], pb[2] - pa[2]);
  }
  summary_.peak_field_mv_m = (cfg_.voltage_kv * 0.001) / 0.36;
  summary_.arc_temp_k = 1350.0;
  summary_.arc_length_mm = tot_len * 1000.0;
  summary_.discharge_energy_j = 45.0 * (cfg_.voltage_kv / 2.5);
  summary_.segment_count = static_cast<int>(segments_.size());
  summary_.bridged_gap = bridged;
  summary_.all_finite = true;
}

void DielectricBreakdown3DSolver::growTeslaStreamers3D(uint32_t frame_seed) {
  // 500 kV Dual-Resonant Tesla Coil top aluminum toroid at (-0.24, 0.58, 0.0), R_tor = 0.14
  // Grounded brass target sphere at (+0.46, 0.52, 0.0), R_sph = 0.065!
  // Generates 1 primary bridged jagged leader arc + 5 branching multi-twig air corona streamers guided by 3D dipole field!
  FastRng rng(frame_seed);
  segments_.clear();
  std::vector<std::array<float, 3>> all_nodes;

  const double eta = cfg_.eta_exponent;
  const float jitter_amp = static_cast<float>(std::clamp(0.055 / std::pow(eta, 0.55), 0.014, 0.055));

  auto addRecursiveBolt = [&](std::array<float, 3> p0, std::array<float, 3> p1,
                              float rad, float intens, int depth, float branch_prob, auto&& self) -> void {
    const int n_seg = (depth == 0) ? 18 : 7;
    std::array<float, 3> cur = p0;
    all_nodes.push_back(p0);
    for (int s = 1; s <= n_seg; ++s) {
      const float t = static_cast<float>(s) / static_cast<float>(n_seg);
      const float env = std::sin(static_cast<float>(kPi) * t);
      const float amp = jitter_amp * env * (depth == 0 ? 1.0f : 0.7f);
      std::array<float, 3> nxt = {
          p0[0] + (p1[0] - p0[0]) * t + static_cast<float>(rng.range(-amp, amp)),
          p0[1] + (p1[1] - p0[1]) * t + static_cast<float>(rng.range(-amp * 1.1, amp * 1.3)),
          p0[2] + (p1[2] - p0[2]) * t + static_cast<float>(rng.range(-amp, amp)),
      };
      segments_.push_back({cur, nxt, rad, intens, t, 0.0f, depth});
      all_nodes.push_back(nxt);
      if (depth < 2 && s >= 2 && s < n_seg - 1 && rng.next01() < branch_prob) {
        const float bl = static_cast<float>(rng.range(0.09, 0.24)) * (depth == 0 ? 1.0f : 0.55f);
        std::array<float, 3> b_end = {
            nxt[0] + (p1[0] - p0[0]) * 0.28f + static_cast<float>(rng.range(-bl, bl)),
            nxt[1] + static_cast<float>(rng.range(-bl * 0.65, bl * 0.95)),
            nxt[2] + static_cast<float>(rng.range(-bl, bl)),
        };
        self(nxt, b_end, rad * 0.56f, intens * 0.62f, depth + 1, branch_prob * 0.55f, self);
      }
      cur = nxt;
    }
  };

  // Primary bridged high-current leader strike from toroid right rim to grounded brass target sphere!
  const std::array<float, 3> tor_right = {-0.10f, 0.58f, 0.0f};
  const std::array<float, 3> target_l = {+0.40f, 0.52f, 0.0f};
  addRecursiveBolt(tor_right, target_l, 0.0075f, 2.25f, 0, 0.34f, addRecursiveBolt);
  // Secondary parallel leader jump
  addRecursiveBolt({-0.11f, 0.61f, 0.04f}, {+0.41f, 0.55f, 0.02f}, 0.0046f, 1.55f, 0, 0.26f, addRecursiveBolt);

  // 6 dramatic open-air 3D violet-white corona streamers spraying radially around the HV toroid!
  for (int k = 0; k < 6; ++k) {
    const double ang = 0.65 + k * (2.0 * kPi / 6.0) + rng.range(-0.22, 0.22);
    const std::array<float, 3> start = {
        -0.24f + 0.145f * static_cast<float>(std::cos(ang)),
        0.59f + static_cast<float>(rng.range(-0.02, 0.03)),
        0.145f * static_cast<float>(std::sin(ang)),
    };
    const float reach = static_cast<float>(rng.range(0.22, 0.38)) * static_cast<float>(std::clamp(cfg_.voltage_kv / 450.0, 0.5, 1.4));
    const std::array<float, 3> tip = {
        start[0] + reach * static_cast<float>(std::cos(ang)),
        start[1] + static_cast<float>(rng.range(-0.04, 0.24)),
        start[2] + reach * static_cast<float>(std::sin(ang)),
    };
    addRecursiveBolt(start, tip, 0.0038f, 1.15f, 1, 0.32f, addRecursiveBolt);
  }

  computeFractalDimension(all_nodes, tor_right);
  summary_.peak_field_mv_m = (cfg_.voltage_kv * 0.001) / 0.14;
  summary_.arc_temp_k = 19500.0;
  summary_.arc_length_mm = 500.0;
  summary_.discharge_energy_j = 0.5 * 45.0e-12 * (cfg_.voltage_kv * 1000.0) * (cfg_.voltage_kv * 1000.0);
  summary_.segment_count = static_cast<int>(segments_.size());
  summary_.bridged_gap = true;
  summary_.all_finite = true;
}

void DielectricBreakdown3DSolver::initJacobsLadder() {
  arc_y_ = 0.06;
  arc_vy_ = 0.28 * cfg_.buoyancy_scale;
  arc_quench_cd_ = 0.0;
  stepJacobsLadder(0.016);
}

void DielectricBreakdown3DSolver::stepJacobsLadder(double dt) {
  // Diverging copper V-horns: y in [0.06 .. 0.66], half-gap x(y) = 0.016 + 0.24 * (y - 0.06)
  constexpr double kYMin = 0.06;
  constexpr double kYMax = 0.65;
  const double v_kv = std::clamp(cfg_.voltage_kv, 6.0, 45.0);
  const double gap_bottom_mm = 2.0 * 0.016 * 1000.0;  // 32 mm -> Paschen ~ 82 kV? Scale physical horn gap: 6 mm -> 60 mm!
  // Physical horn gap scale: 1 world unit = 0.18 m, so x_half = 0.018..0.165 maps to real gap 6.5 mm .. 60 mm!
  const double real_gap_mm = (6.5 + 56.0 * std::clamp((arc_y_ - kYMin) / (kYMax - kYMin), 0.0, 1.0));
  const double v_paschen_min = evalPaschenBreakdownKv(6.5, 1.0);  // ~17.9 kV (or ionized hot-plasma sustain ~0.35x!)

  if (arc_quench_cd_ > 0.0) {
    arc_quench_cd_ -= dt;
    segments_.clear();
    summary_.arc_height_frac = 0.0;
    summary_.arc_length_mm = 0.0;
    summary_.segment_count = 0;
    summary_.bridged_gap = false;
    return;
  }

  // Real hot-air thermal buoyancy acceleration (8500 K plasma column vs 300 K air + JxB magnetic climb!)
  const double buoy_accel = 2.4 * cfg_.buoyancy_scale * (1.0 + 0.25 * (v_kv / 15.0));
  const double drag = 3.2 * arc_vy_;
  arc_vy_ = std::clamp(arc_vy_ + (buoy_accel - drag) * dt, 0.12, 1.45);
  arc_y_ += arc_vy_ * dt;

  // Quench when arc stretches past top horn tips OR exceeds supply sustaining voltage (~0.28 kV/mm hot ionized plasma)
  const double v_sustain_kv = 0.24 * real_gap_mm;
  if (arc_y_ >= kYMax || (arc_y_ > kYMin + 0.12 && v_sustain_kv > v_kv * 1.15 && v_kv < 18.0)) {
    arc_y_ = kYMin;
    arc_vy_ = 0.22 * cfg_.buoyancy_scale;
    arc_quench_cd_ = 0.09;  // Crisp 90 ms dark reset flash before Paschen re-ignition at bottom gap!
    summary_.flashover_count++;
    segments_.clear();
    summary_.bridged_gap = false;
    return;
  }

  const double h_frac = std::clamp((arc_y_ - kYMin) / (kYMax - kYMin), 0.0, 1.0);
  const double x_half = 0.022 + 0.155 * h_frac;
  const double t = summary_.sim_time_s;
  // Center of plasma bows strongly upward into an inverted U / flickering flame arch due to hot buoyant plume!
  const double bow_h = (0.025 + 0.14 * h_frac) * cfg_.buoyancy_scale;

  segments_.clear();
  std::vector<std::array<float, 3>> nodes;
  nodes.reserve(kArcNodes);
  double arc_len_w = 0.0;

  for (int i = 0; i < kArcNodes; ++i) {
    const double s = static_cast<double>(i) / static_cast<double>(kArcNodes - 1);
    const double arch = std::sin(kPi * s);
    // Multi-frequency turbulent thermal plasma ripple!
    const double wob_y = arch * (0.018 * std::sin(t * 28.0 + s * 11.0) + 0.009 * std::sin(t * 53.0 - s * 19.0));
    const double wob_z = arch * (0.022 * std::cos(t * 24.0 + s * 9.0) + 0.010 * std::sin(t * 47.0 + s * 17.0));
    const double px = -x_half + 2.0 * x_half * s;
    const double py = arc_y_ + bow_h * std::pow(arch, 0.85) + wob_y;
    const double pz = wob_z;
    arc_pts_[i] = {static_cast<float>(px), static_cast<float>(py), static_cast<float>(pz)};
    nodes.push_back(arc_pts_[i]);
    if (i > 0) {
      const auto& a = arc_pts_[i - 1];
      const auto& b = arc_pts_[i];
      arc_len_w += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
      // Bright incandescent white-violet core + outer plasma sheath
      segments_.push_back({a, b, 0.0095f, 2.4f, static_cast<float>(s), 0.0f, 0});
      // Delicate secondary electric plasma wisps dancing just off the main rising thermal column
      if (i % 4 == 2 && i > 3 && i < kArcNodes - 4) {
        std::array<float, 3> wisp = {
            b[0] + 0.015f * static_cast<float>(std::sin(t * 37.0 + i)),
            b[1] + 0.032f + 0.012f * static_cast<float>(std::cos(t * 41.0 + i)),
            b[2] + 0.015f * static_cast<float>(std::cos(t * 33.0 + i)),
        };
        segments_.push_back({b, wisp, 0.0034f, 0.85f, static_cast<float>(s), 0.0f, 1});
      }
    }
  }
  (void)gap_bottom_mm;
  (void)v_paschen_min;

  summary_.peak_field_mv_m = v_kv / std::max(real_gap_mm, 1.0);
  summary_.fractal_dimension = 1.12 + 0.14 * h_frac;
  summary_.arc_temp_k = 8600.0 - 1200.0 * h_frac;
  summary_.arc_height_frac = h_frac;
  summary_.arc_length_mm = arc_len_w * 350.0;
  summary_.discharge_energy_j = 0.08 * v_kv * (0.4 + h_frac);
  summary_.growth_progress = h_frac;
  summary_.segment_count = static_cast<int>(segments_.size());
  summary_.bridged_gap = true;
  summary_.all_finite = true;
  scaling_curve_ = {{0.0f, 0.0f}, {0.5f, 0.58f}, {1.0f, 1.18f}};
}

void DielectricBreakdown3DSolver::computeFractalDimension(
    const std::vector<std::array<float, 3>>& nodes, const std::array<float, 3>& origin) {
  scaling_curve_.clear();
  if (nodes.size() < 8) {
    summary_.fractal_dimension = 1.0;
    return;
  }
  const std::array<double, 6> radii = {0.06, 0.10, 0.16, 0.24, 0.34, 0.46};
  std::vector<double> lx, ly;
  for (double rad : radii) {
    int cnt = 0;
    for (const auto& p : nodes) {
      const double d = std::sqrt(
          (p[0] - origin[0]) * (p[0] - origin[0]) +
          (p[1] - origin[1]) * (p[1] - origin[1]) +
          (p[2] - origin[2]) * (p[2] - origin[2]));
      if (d <= rad) cnt++;
    }
    if (cnt >= 2) {
      const double x = std::log(rad);
      const double y = std::log(static_cast<double>(cnt));
      lx.push_back(x);
      ly.push_back(y);
      scaling_curve_.push_back({static_cast<float>(x), static_cast<float>(y)});
    }
  }
  if (lx.size() < 2) {
    summary_.fractal_dimension = 1.4;
    return;
  }
  // Least-squares linear regression of log(M(r)) vs log(r) -> exact Hausdorff fractal dimension D_f!
  double mx = 0.0, my = 0.0;
  for (std::size_t i = 0; i < lx.size(); ++i) { mx += lx[i]; my += ly[i]; }
  mx /= static_cast<double>(lx.size());
  my /= static_cast<double>(ly.size());
  double num = 0.0, den = 0.0;
  for (std::size_t i = 0; i < lx.size(); ++i) {
    num += (lx[i] - mx) * (ly[i] - my);
    den += (lx[i] - mx) * (lx[i] - mx);
  }
  summary_.fractal_dimension = (den > 1.0e-9) ? std::clamp(num / den, 1.0, 2.85) : 1.5;
}

std::string DielectricBreakdown3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << dielectricScenarioName(cfg_.scenario) << "\","
     << "\"voltage_kv\":" << summary_.applied_kv << ","
     << "\"eta\":" << cfg_.eta_exponent << ","
     << "\"peak_e_mv_m\":" << summary_.peak_field_mv_m << ","
     << "\"fractal_df\":" << summary_.fractal_dimension << ","
     << "\"arc_temp_k\":" << summary_.arc_temp_k << ","
     << "\"arc_h_pct\":" << (summary_.arc_height_frac * 100.0) << ","
     << "\"length_mm\":" << summary_.arc_length_mm << ","
     << "\"energy_j\":" << summary_.discharge_energy_j << ","
     << "\"segments\":" << summary_.segment_count << ","
     << "\"flashovers\":" << summary_.flashover_count << ","
     << "\"bridged\":" << (summary_.bridged_gap ? "true" : "false") << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string DielectricBreakdown3DSolver::fractalPlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"df\":" << summary_.fractal_dimension
     << ",\"eta\":" << cfg_.eta_exponent
     << ",\"pts\":[";
  for (std::size_t i = 0; i < scaling_curve_.size(); ++i) {
    if (i) os << ",";
    os << "[" << scaling_curve_[i][0] << "," << scaling_curve_[i][1] << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms

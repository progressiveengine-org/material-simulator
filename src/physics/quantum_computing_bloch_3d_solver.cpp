#include "physics/quantum_computing_bloch_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
using cplx = std::complex<double>;
constexpr double kPi = 3.14159265358979323846;
constexpr int kDim = 4;  // Two-qubit Hilbert space

inline std::size_t at(int r, int c) { return static_cast<std::size_t>(r * kDim + c); }
inline double clampD(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }

std::array<cplx, 4> rotX(double th) {
  const double c = std::cos(th / 2.0), s = std::sin(th / 2.0);
  return {cplx(c, 0.0), cplx(0.0, -s), cplx(0.0, -s), cplx(c, 0.0)};
}
std::array<cplx, 4> rotZ(double th) {
  return {std::polar(1.0, -th / 2.0), cplx(0.0, 0.0), cplx(0.0, 0.0), std::polar(1.0, th / 2.0)};
}
std::array<cplx, 4> hadamard2() {
  const double h = std::sqrt(0.5);
  return {cplx(h, 0.0), cplx(h, 0.0), cplx(h, 0.0), cplx(-h, 0.0)};
}
// U = cos(th/2) I - i sin(th/2) (nx sx + ny sy + nz sz)
std::array<cplx, 4> rotAxis(double nx, double ny, double nz, double th) {
  const double n = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (n < 1.0e-14) return {cplx(1, 0), cplx(0, 0), cplx(0, 0), cplx(1, 0)};
  nx /= n; ny /= n; nz /= n;
  const double c = std::cos(th / 2.0), s = std::sin(th / 2.0);
  return {cplx(c, -s * nz), cplx(-s * ny, -s * nx),
          cplx(s * ny, -s * nx), cplx(c, s * nz)};
}
}  // namespace

double evalRabiPopulation(double rabi_mhz, double detuning_mhz, double t_us) {
  // Frequencies given as f = omega/(2 pi) in MHz. Convert to rad/us: w = 2*pi*f_MHz*1e-3.
  const double w = 2.0 * kPi * rabi_mhz * 1.0e-3;
  const double d = 2.0 * kPi * detuning_mhz * 1.0e-3;
  const double gen = std::sqrt(w * w + d * d);
  if (gen < 1.0e-14) return 0.0;
  const double amp = (w * w) / (w * w + d * d);
  const double s = std::sin(0.5 * gen * t_us);
  return amp * s * s;
}

double evalConcurrence(const std::array<cplx, 16>& rho) {
  // Exact Wootters concurrence via the X-state closed form (all our states are X-shaped).
  // C = 2 max(0, |rho_03| - sqrt(rho11 rho22), |rho_12| - sqrt(rho00 rho33)).
  const double r00 = std::real(rho[at(0, 0)]);
  const double r11 = std::real(rho[at(1, 1)]);
  const double r22 = std::real(rho[at(2, 2)]);
  const double r33 = std::real(rho[at(3, 3)]);
  const double c1 = std::abs(rho[at(0, 3)]) - std::sqrt(std::max(0.0, r11 * r22));
  const double c2 = std::abs(rho[at(1, 2)]) - std::sqrt(std::max(0.0, r00 * r33));
  return clampD(2.0 * std::max(0.0, std::max(c1, c2)), 0.0, 1.0);
}

double evalNegativity(const std::array<cplx, 16>& rho) {
  // Partial transpose over subsystem A. For an X-state
  //   rho = [[r00, 0, 0, w], [0, r11, z, 0], [0, z*, r22, 0], [w*, 0, 0, r33]]
  // the A-transpose *swaps* the two coherence blocks (rho^T_A_03 = z, rho^T_A_12 = w),
  // which block-diagonalises it into the {0,3} and {1,2} sectors.
  const double r00 = std::real(rho[at(0, 0)]);
  const double r11 = std::real(rho[at(1, 1)]);
  const double r22 = std::real(rho[at(2, 2)]);
  const double r33 = std::real(rho[at(3, 3)]);
  const double c03 = std::abs(rho[at(0, 3)]);
  const double c12 = std::abs(rho[at(1, 2)]);
  // {0,3} sector: 0.5*(r00+r33) +- 0.5*sqrt((r00-r33)^2 + 4*|rho12|^2)
  // {1,2} sector: 0.5*(r11+r22) +- 0.5*sqrt((r11-r22)^2 + 4*|rho03|^2)
  const double s1_mid = 0.5 * (r00 + r33);
  const double s1_dev = 0.5 * std::sqrt((r00 - r33) * (r00 - r33) + 4.0 * c12 * c12);
  const double s2_mid = 0.5 * (r11 + r22);
  const double s2_dev = 0.5 * std::sqrt((r11 - r22) * (r11 - r22) + 4.0 * c03 * c03);
  const double e[4] = {s1_mid + s1_dev, s1_mid - s1_dev, s2_mid + s2_dev, s2_mid - s2_dev};
  double sum_abs = 0.0;
  for (double v : e) sum_abs += std::abs(v);
  return std::max(0.0, 0.5 * (sum_abs - 1.0));
}

double evalChshParameter(const std::array<cplx, 16>& rho) {
  // Exact Horodecki-Rudnicki-Horodecki (1995) criterion:
  //   S_max = 2 * sqrt(u1 + u2), where u1 >= u2 are the two largest eigenvalues of T^T T
  //   and T_ij = Tr[rho (sigma_i ⊗ sigma_j)] is the real 3x3 correlation matrix.
  // For the maximally entangled |Phi+> this yields exactly 2*sqrt(2) = Tsirelson bound, never 4.
  const cplx sx[2][2] = {{cplx(0, 0), cplx(1, 0)}, {cplx(1, 0), cplx(0, 0)}};
  const cplx sy[2][2] = {{cplx(0, 0), cplx(0, -1)}, {cplx(0, 1), cplx(0, 0)}};
  const cplx sz[2][2] = {{cplx(1, 0), cplx(0, 0)}, {cplx(0, 0), cplx(-1, 0)}};
  const cplx(*paulis[3])[2] = {sx, sy, sz};

  double T[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      cplx acc{0.0, 0.0};
      for (int ia = 0; ia < 2; ++ia) {
        for (int ib = 0; ib < 2; ++ib) {
          for (int ja = 0; ja < 2; ++ja) {
            for (int jb = 0; jb < 2; ++jb) {
              acc += std::conj(paulis[i][ja][ia]) * std::conj(paulis[j][jb][ib]) * rho[at(ia * 2 + ib, ja * 2 + jb)];
            }
          }
        }
      }
      T[i][j] = std::real(acc);
    }
  }
  // M = T^T T (real symmetric 3x3)
  double M[3][3]{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double s = 0.0;
      for (int k = 0; k < 3; ++k) s += T[k][i] * T[k][j];
      M[i][j] = s;
    }
  }
  // Cyclic Jacobi eigen-decomposition of the symmetric matrix M
  double a[3][3];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) a[i][j] = M[i][j];
  for (int sweep = 0; sweep < 40; ++sweep) {
    const double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    if (off < 1.0e-24) break;
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        if (std::abs(a[p][q]) < 1.0e-18) continue;
        const double theta = 0.5 * std::atan2(2.0 * a[p][q], a[q][q] - a[p][p]);
        const double c = std::cos(theta), s = std::sin(theta);
        const double app = a[p][p], aqq = a[q][q], apq = a[p][q];
        // Rotate the 2x2 block analytically
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (int k = 0; k < 3; ++k) {
          if (k == p || k == q) continue;
          const double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[p][k] = a[k][p];
          a[k][q] = s * akp + c * akq;
          a[q][k] = a[k][q];
        }
      }
    }
  }
  double ev[3] = {a[0][0], a[1][1], a[2][2]};
  std::sort(ev, ev + 3, std::greater<double>());
  const double u1 = std::max(0.0, ev[0]);
  const double u2 = std::max(0.0, ev[1]);
  const double s_max = 2.0 * std::sqrt(u1 + u2);
  // Clamp to the Tsirelson bound 2*sqrt(2) (numerical round-off guard)
  return clampD(s_max, 0.0, 2.0 * std::sqrt(2.0));
}

QuantumComputingScenario parseQuantumComputingScenario(const std::string& name) {
  if (name == "rabi_oscillation" || name == "rabi") return QuantumComputingScenario::RabiOscillation;
  if (name == "ramsey_interferometry" || name == "ramsey") return QuantumComputingScenario::RamseyInterferometry;
  if (name == "grover_search_2q" || name == "grover") return QuantumComputingScenario::GroverSearch2Qubit;
  return QuantumComputingScenario::BellStateEntanglement;
}

std::string quantumComputingScenarioName(QuantumComputingScenario s) {
  switch (s) {
    case QuantumComputingScenario::RabiOscillation: return "rabi_oscillation";
    case QuantumComputingScenario::BellStateEntanglement: return "bell_state_entanglement";
    case QuantumComputingScenario::RamseyInterferometry: return "ramsey_interferometry";
    case QuantumComputingScenario::GroverSearch2Qubit: return "grover_search_2q";
  }
  return "bell_state_entanglement";
}

QuantumComputingBloch3DSolver::QuantumComputingBloch3DSolver(const QuantumComputingConfig& cfg) {
  reset(cfg);
}

void QuantumComputingBloch3DSolver::reset(const QuantumComputingConfig& cfg, int warmup_frames) {
  cfg_ = cfg;
  cfg_.rabi_freq_mhz = clampD(cfg_.rabi_freq_mhz, 0.5, 60.0);
  cfg_.detuning_mhz = clampD(cfg_.detuning_mhz, -40.0, 40.0);
  cfg_.t1_us = clampD(cfg_.t1_us, 5.0, 600.0);
  cfg_.t2_us = std::min(clampD(cfg_.t2_us, 3.0, 600.0), 2.0 * cfg_.t1_us);

  omega_rad_us_ = 2.0 * kPi * cfg_.rabi_freq_mhz * 1.0e-3;
  detune_rad_us_ = 2.0 * kPi * cfg_.detuning_mhz * 1.0e-3;

  rho_ = {};
  rho_[at(0, 0)] = cplx(1.0, 0.0);
  summary_ = QuantumComputingSummary{};
  summary_.rabi_peak_p1 = (omega_rad_us_ * omega_rad_us_) /
                          (omega_rad_us_ * omega_rad_us_ + detune_rad_us_ * detune_rad_us_ + 1.0e-30);
  summary_.generalized_rabi_mhz =
      std::sqrt(cfg_.rabi_freq_mhz * cfg_.rabi_freq_mhz + cfg_.detuning_mhz * cfg_.detuning_mhz);
  trail_a_.clear();
  trail_b_.clear();
  phase_accum_ = 0.0;
  sequence_fired_ = false;
  drive_on_ = false;

  const auto sc = cfg_.scenario;
  if (sc == QuantumComputingScenario::BellStateEntanglement) {
    prepareBellPair();
  } else if (sc == QuantumComputingScenario::GroverSearch2Qubit) {
    prepareGrover();
  } else if (sc == QuantumComputingScenario::RamseyInterferometry) {
    // First pi/2 pulse, then free precession
    applySingleQubitUnitary(0, hadamard2());
  } else {
    drive_on_ = true;
  }

  updateMetrics();
  const int warm = (warmup_frames >= 0) ? warmup_frames
                 : (sc == QuantumComputingScenario::RabiOscillation ? 22
                 : (sc == QuantumComputingScenario::RamseyInterferometry ? 16 : 6));
  for (int i = 0; i < warm; ++i) step(0.02);
}

void QuantumComputingBloch3DSolver::updateLiveControls(const QuantumComputingConfig& cfg) {
  const bool changed = std::abs(cfg.rabi_freq_mhz - cfg_.rabi_freq_mhz) > 0.05 ||
                       std::abs(cfg.detuning_mhz - cfg_.detuning_mhz) > 0.05 ||
                       std::abs(cfg.t1_us - cfg_.t1_us) > 0.5 ||
                       std::abs(cfg.t2_us - cfg_.t2_us) > 0.5;
  if (changed) {
    reset(cfg);
  } else {
    cfg_.drive_phase = cfg.drive_phase;
  }
}

void QuantumComputingBloch3DSolver::applySingleQubitUnitary(int qubit, const std::array<cplx, 4>& u) {
  // Build the 4x4 operator U ⊗ I (qubit 0) or I ⊗ U (qubit 1), then rho <- Op rho Op^dagger.
  cplx op[4][4]{};
  const cplx eye[2][2] = {{cplx(1, 0), cplx(0, 0)}, {cplx(0, 0), cplx(1, 0)}};
  const cplx m[2][2] = {{u[0], u[1]}, {u[2], u[3]}};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      const int ia = (i >> 1) & 1, ib = i & 1;
      const int ja = (j >> 1) & 1, jb = j & 1;
      op[i][j] = (qubit == 0) ? (m[ia][ja] * eye[ib][jb]) : (eye[ia][ja] * m[ib][jb]);
    }
  }
  cplx tmp[4][4]{};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      cplx acc{0.0, 0.0};
      for (int k = 0; k < 4; ++k) acc += op[i][k] * rho_[at(k, j)];
      tmp[i][j] = acc;
    }
  }
  std::array<cplx, 16> out{};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      cplx acc{0.0, 0.0};
      for (int k = 0; k < 4; ++k) acc += tmp[i][k] * std::conj(op[j][k]);
      out[at(i, j)] = acc;
    }
  }
  rho_ = out;
}

void QuantumComputingBloch3DSolver::applyAmplitudeDamping(int qubit, double p) {
  p = clampD(p, 0.0, 1.0);
  if (p < 1.0e-15) return;
  const double sp = std::sqrt(p), sq = std::sqrt(1.0 - p);
  const cplx k0[2][2] = {{cplx(1, 0), cplx(0, 0)}, {cplx(0, 0), cplx(sq, 0)}};
  const cplx k1[2][2] = {{cplx(0, 0), cplx(sp, 0)}, {cplx(0, 0), cplx(0, 0)}};
  const cplx eye[2][2] = {{cplx(1, 0), cplx(0, 0)}, {cplx(0, 0), cplx(1, 0)}};

  auto applyKraus = [&](const cplx k[2][2], std::array<cplx, 16>& acc_out) {
    cplx op[4][4]{};
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        const int ia = (i >> 1) & 1, ib = i & 1;
        const int ja = (j >> 1) & 1, jb = j & 1;
        op[i][j] = (qubit == 0) ? (k[ia][ja] * eye[ib][jb]) : (eye[ia][ja] * k[ib][jb]);
      }
    }
    cplx tmp[4][4]{};
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        cplx s{0.0, 0.0};
        for (int m = 0; m < 4; ++m) s += op[i][m] * rho_[at(m, j)];
        tmp[i][j] = s;
      }
    }
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        cplx s{0.0, 0.0};
        for (int m = 0; m < 4; ++m) s += tmp[i][m] * std::conj(op[j][m]);
        acc_out[at(i, j)] += s;
      }
    }
  };

  std::array<cplx, 16> out{};
  applyKraus(k0, out);
  applyKraus(k1, out);
  rho_ = out;
}

void QuantumComputingBloch3DSolver::applyDephasing(int qubit, double gamma) {
  gamma = clampD(gamma, 0.0, 1.0);
  if (gamma < 1.0e-15) return;
  const double keep = std::sqrt(std::max(0.0, 1.0 - gamma));
  for (int i = 0; i < kDim; ++i) {
    for (int j = 0; j < kDim; ++j) {
      const bool pi = (qubit == 0) ? (((i >> 1) & 1) != 0) : ((i & 1) != 0);
      const bool pj = (qubit == 0) ? (((j >> 1) & 1) != 0) : ((j & 1) != 0);
      if (pi != pj) rho_[at(i, j)] *= keep;
    }
  }
}

void QuantumComputingBloch3DSolver::relax(double dt_us) {
  const double p1 = 1.0 - std::exp(-dt_us / std::max(1.0e-6, cfg_.t1_us));
  const double rate_total = 1.0 / std::max(1.0e-6, cfg_.t2_us);
  const double rate_amp = 1.0 / std::max(1.0e-6, cfg_.t1_us);
  const double rate_phi = std::max(0.0, rate_total - 0.5 * rate_amp);
  const double gp = 1.0 - std::exp(-rate_phi * dt_us);
  applyAmplitudeDamping(0, p1);
  applyAmplitudeDamping(1, p1);
  applyDephasing(0, gp);
  applyDephasing(1, gp);
  double tr = 0.0;
  for (int i = 0; i < kDim; ++i) tr += std::real(rho_[at(i, i)]);
  if (tr > 1.0e-12) {
    for (auto& v : rho_) v /= tr;
  }
}

void QuantumComputingBloch3DSolver::prepareBellPair() {
  // |00> --H(q0)--> (|0>+|1>)|0>/sqrt2 --CNOT(q0->q1)--> (|00>+|11>)/sqrt2 = |Phi+>
  rho_ = {};
  rho_[at(0, 0)] = cplx(1.0, 0.0);
  applySingleQubitUnitary(0, hadamard2());
  applyCnot(0, 1);
}

void QuantumComputingBloch3DSolver::prepareGrover() {
  // |s> = (|00>+|01>+|10>+|11>)/2 ; oracle marks |11> ; diffusion amplifies |11> to probability 1.
  rho_ = {};
  for (int i = 0; i < kDim; ++i)
    for (int j = 0; j < kDim; ++j) rho_[at(i, j)] = cplx(0.25, 0.0);
  // Oracle: sign flip on |11>
  for (int i = 0; i < kDim; ++i) {
    rho_[at(3, i)] = -rho_[at(3, i)];
    rho_[at(i, 3)] = -rho_[at(i, 3)];
  }
  // Diffusion operator D = 2|s><s| - I applied on both sides
  std::array<cplx, 16> out{};
  for (int i = 0; i < kDim; ++i) {
    for (int j = 0; j < kDim; ++j) {
      cplx acc{0.0, 0.0};
      for (int k = 0; k < kDim; ++k) {
        for (int l = 0; l < kDim; ++l) {
          const double mi = 0.5 - ((i == k) ? 1.0 : 0.0);
          const double ml = 0.5 - ((l == j) ? 1.0 : 0.0);
          acc += mi * rho_[at(k, l)] * ml;
        }
      }
      out[at(i, j)] = acc;
    }
  }
  rho_ = out;
}

BlochVector3D QuantumComputingBloch3DSolver::evalBloch(int qubit) const {
  // Index layout everywhere in this solver is i = (a << 1) | b with a = qubit 0 (most significant)
  // and b = qubit 1. Reduced density matrix element r_mn is therefore obtained by tracing out the
  // *other* qubit, i.e. summing rho[(m,o),(n,o)] for qubit 0 and rho[(o,m),(o,n)] for qubit 1.
  cplx r00{0.0, 0.0}, r01{0.0, 0.0}, r11{0.0, 0.0};
  for (int o = 0; o < 2; ++o) {
    const int i00 = (qubit == 0) ? ((0 << 1) | o) : ((o << 1) | 0);
    const int i11 = (qubit == 0) ? ((1 << 1) | o) : ((o << 1) | 1);
    const int i01 = (qubit == 0) ? ((0 << 1) | o) : ((o << 1) | 1);
    const int i10 = (qubit == 0) ? ((1 << 1) | o) : ((o << 1) | 0);
    r00 += rho_[at(i00, i00)];
    r11 += rho_[at(i11, i11)];
    r01 += rho_[at(i01, i10)];
  }
  BlochVector3D b{};
  b.x = 2.0 * std::real(r01);
  b.y = -2.0 * std::imag(r01);
  b.z = std::real(r00 - r11);
  b.purity = std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z);
  return b;
}

void QuantumComputingBloch3DSolver::applyHadamard(int qubit) {
  applySingleQubitUnitary(qubit, hadamard2());
  updateMetrics();
}

void QuantumComputingBloch3DSolver::applyCnot(int control, int target) {
  if (control == target) return;
  // CNOT permutation: |c,t> -> |c, t XOR c>
  std::array<cplx, 16> out{};
  auto mapIdx = [&](int i) {
    const int c = (control == 0) ? ((i >> 1) & 1) : (i & 1);
    const int t = (target == 0) ? ((i >> 1) & 1) : (i & 1);
    const int nt = t ^ c;
    if (control == 0 && target == 1) return (c << 1) | nt;
    if (control == 1 && target == 0) return (nt << 1) | c;
    return i;
  };
  for (int i = 0; i < kDim; ++i) {
    for (int j = 0; j < kDim; ++j) {
      out[at(mapIdx(i), mapIdx(j))] = rho_[at(i, j)];
    }
  }
  rho_ = out;
  updateMetrics();
}

void QuantumComputingBloch3DSolver::applyPiPulse() {
  applySingleQubitUnitary(0, rotX(kPi));
  updateMetrics();
}

void QuantumComputingBloch3DSolver::triggerGateSequence() {
  prepareBellPair();
  sequence_fired_ = true;
  updateMetrics();
}

void QuantumComputingBloch3DSolver::step(double dt_frame) {
  const double dt = clampD(dt_frame, 1.0e-5, 0.05);
  const double dt_us = dt * 14.0;
  summary_.sim_time_us += dt_us;

  const auto sc = cfg_.scenario;
  if (sc == QuantumComputingScenario::RabiOscillation) {
    const double w = omega_rad_us_, d = detune_rad_us_;
    const double gen = std::sqrt(w * w + d * d + 1.0e-30);
    // Resonant/detuned drive: rotation about (Omega, 0, Delta) by the generalized Rabi angle
    applySingleQubitUnitary(0, rotAxis(w, 0.0, d, gen * dt_us));
    relax(dt_us);
  } else if (sc == QuantumComputingScenario::RamseyInterferometry) {
    // pi/2 - free precession tau - pi/2, repeating every 2*tau
    phase_accum_ += dt_us;
    applySingleQubitUnitary(0, rotZ(detune_rad_us_ * dt_us));  // free precession
    relax(dt_us);
    if (phase_accum_ >= 2.0 * ramsey_tau_us_) {
      phase_accum_ = 0.0;
      rho_ = {};
      rho_[at(0, 0)] = cplx(1.0, 0.0);
      applySingleQubitUnitary(0, hadamard2());
    }
  } else if (sc == QuantumComputingScenario::BellStateEntanglement) {
    relax(dt_us);
    if (evalConcurrence(rho_) < 0.30) prepareBellPair();
  } else {
    relax(dt_us * 0.30);
    phase_accum_ += dt_us;
    if (phase_accum_ > 55.0) {
      phase_accum_ = 0.0;
      prepareGrover();
    }
  }

  updateMetrics();
}

void QuantumComputingBloch3DSolver::updateMetrics() {
  bool ok = true;
  for (const auto& v : rho_) {
    if (!std::isfinite(std::real(v)) || !std::isfinite(std::imag(v))) ok = false;
  }
  double tr = 0.0;
  for (int i = 0; i < kDim; ++i) tr += std::real(rho_[at(i, i)]);
  if (tr > 1.0e-12 && std::abs(tr - 1.0) > 1.0e-12) {
    for (auto& v : rho_) v /= tr;
  }

  summary_.p00 = clampD(std::real(rho_[at(0, 0)]), 0.0, 1.0);
  summary_.p01 = clampD(std::real(rho_[at(1, 1)]), 0.0, 1.0);
  summary_.p10 = clampD(std::real(rho_[at(2, 2)]), 0.0, 1.0);
  summary_.p11 = clampD(std::real(rho_[at(3, 3)]), 0.0, 1.0);

  summary_.qubit_a = evalBloch(0);
  summary_.qubit_b = evalBloch(1);
  summary_.qubit_c = summary_.qubit_b;
  summary_.rabi_p1 = clampD(0.5 * (1.0 - summary_.qubit_a.z), 0.0, 1.0);
  summary_.coherence_01 = std::abs(rho_[at(0, 1)]);

  summary_.concurrence = evalConcurrence(rho_);
  summary_.negativity = evalNegativity(rho_);
  summary_.chsh_s = evalChshParameter(rho_);
  summary_.bell_violation = (summary_.chsh_s > 2.0 + 1.0e-6);

  const double r = clampD(summary_.qubit_a.purity, 0.0, 1.0);
  const double lp = 0.5 * (1.0 + r), lm = 0.5 * (1.0 - r);
  auto log2s = [](double v) { return (v > 1.0e-12) ? (-v * std::log2(v)) : 0.0; };
  summary_.entanglement_entropy = clampD(log2s(lp) + log2s(lm), 0.0, 1.0);

  if (cfg_.scenario == QuantumComputingScenario::BellStateEntanglement) {
    const cplx amp = 0.5 * (rho_[at(0, 0)] + rho_[at(0, 3)] + rho_[at(3, 0)] + rho_[at(3, 3)]);
    summary_.fidelity = clampD(std::real(amp), 0.0, 1.0);
  } else if (cfg_.scenario == QuantumComputingScenario::GroverSearch2Qubit) {
    summary_.fidelity = summary_.p11;
  } else {
    summary_.fidelity = clampD(0.5 * (1.0 - summary_.qubit_a.z), 0.0, 1.0);
  }

  trail_a_.push_back({static_cast<float>(summary_.qubit_a.x), static_cast<float>(summary_.qubit_a.z),
                      static_cast<float>(summary_.qubit_a.y)});
  trail_b_.push_back({static_cast<float>(summary_.qubit_b.x), static_cast<float>(summary_.qubit_b.z),
                      static_cast<float>(summary_.qubit_b.y)});
  if (trail_a_.size() > 200) trail_a_.erase(trail_a_.begin());
  if (trail_b_.size() > 200) trail_b_.erase(trail_b_.begin());

  summary_.all_finite = ok && std::isfinite(summary_.concurrence) && std::isfinite(summary_.chsh_s);
}

std::string QuantumComputingBloch3DSolver::statusJson() const {
  char buf[1400];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"t_us\":%.2f,\"p1\":%.4f,\"peak_p1\":%.4f,\"gen_rabi\":%.2f,"
      "\"concurrence\":%.4f,\"negativity\":%.4f,\"entropy\":%.4f,\"chsh\":%.4f,"
      "\"fidelity\":%.4f,\"coherence\":%.4f,"
      "\"p00\":%.4f,\"p01\":%.4f,\"p10\":%.4f,\"p11\":%.4f,"
      "\"ax\":%.4f,\"ay\":%.4f,\"az\":%.4f,\"bx\":%.4f,\"by\":%.4f,\"bz\":%.4f,"
      "\"t1\":%.1f,\"t2\":%.1f,\"rabi\":%.1f,\"detune\":%.1f,"
      "\"bell_violation\":%s,\"all_finite\":%s}",
      quantumComputingScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time_us, summary_.rabi_p1, summary_.rabi_peak_p1, summary_.generalized_rabi_mhz,
      summary_.concurrence, summary_.negativity, summary_.entanglement_entropy, summary_.chsh_s,
      summary_.fidelity, summary_.coherence_01,
      summary_.p00, summary_.p01, summary_.p10, summary_.p11,
      summary_.qubit_a.x, summary_.qubit_a.y, summary_.qubit_a.z,
      summary_.qubit_b.x, summary_.qubit_b.y, summary_.qubit_b.z,
      cfg_.t1_us, cfg_.t2_us, cfg_.rabi_freq_mhz, cfg_.detuning_mhz,
      summary_.bell_violation ? "true" : "false",
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string QuantumComputingBloch3DSolver::rabiPlotJson() const {
  std::ostringstream os;
  os << "{\"rabi\":" << cfg_.rabi_freq_mhz << ",\"detune\":" << cfg_.detuning_mhz
     << ",\"peak\":" << summary_.rabi_peak_p1 << ",\"pts\":[";
  constexpr int kN = 56;
  const double t_max = (cfg_.scenario == QuantumComputingScenario::RabiOscillation) ? 240.0 : 160.0;
  for (int i = 0; i <= kN; ++i) {
    const double t = t_max * (static_cast<double>(i) / static_cast<double>(kN));
    const double p_ideal = evalRabiPopulation(cfg_.rabi_freq_mhz, cfg_.detuning_mhz, t);
    const double env = std::exp(-t / std::max(5.0, cfg_.t1_us));
    if (i > 0) os << ",";
    os << "{\"t\":" << t << ",\"ideal\":" << p_ideal << ",\"decay\":" << (p_ideal * env) << ",\"env\":" << env << "}";
  }
  os << "],\"cur_t\":" << summary_.sim_time_us << ",\"cur_p\":" << summary_.rabi_p1 << "}";
  return os.str();
}

}  // namespace ms

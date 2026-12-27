#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class LhcEventScenario : int {
  Higgs4MuGolden = 0,   // H -> ZZ* -> mu+ mu- mu+ mu- (M_H = 125.1 GeV, 4 penetrating crimson muon tracks!)
  Higgs2E2MuEcal = 1,   // H -> ZZ* -> e+ e- mu+ mu- (M_H = 125.1 GeV, blazing emerald ECAL towers + 2 muons!)
  TopAntiTopDijet = 2,  // t t-bar -> b b-bar + multi-jet HCAL towers + lepton + missing E_T neutrino!
  PbPbQgpHeavyIon = 3,  // 5.02 TeV Pb-Pb Heavy-Ion Quark-Gluon Plasma relativistic charged-hadron splash!
};

enum class ParticleKind : int {
  Muon = 0,
  Electron = 1,
  Hadron = 2,
  Photon = 3,
  NeutrinoMet = 4,
};

struct LhcConfig {
  LhcEventScenario scenario = LhcEventScenario::Higgs4MuGolden;
  double solenoid_bz_t = 3.8;     // CMS axial superconducting solenoid magnetic field B_z (0.5 .. 6.0 Tesla)
  double beam_energy_tev = 13.6;  // LHC Run-3 center-of-mass collision energy sqrt(s) (5.0 .. 14.0 TeV)
  double pt_cut_gev = 1.5;        // Track reconstruction transverse momentum threshold (0.5 .. 15.0 GeV/c)
  int event_seed = 2012;          // Collision event ID / pseudorandom seed
  bool cutaway_barrel = true;     // 270-deg CMS solenoid & muon-yoke cutaway to view inner tracks & towers
};

struct LhcTrack3D {
  ParticleKind kind = ParticleKind::Hadron;
  int charge = 1;                 // -1, 0, +1
  double pt_gev = 10.0;
  double eta = 0.0;
  double phi = 0.0;
  double energy_gev = 10.0;
  double px = 0.0, py = 0.0, pz = 0.0;
  double helix_radius_m = 10.0;   // Exact cyclotron radius R = p_T / (0.299792 * |q| * B_z)
  bool is_signal_lepton = false;
  std::vector<std::array<float, 3>> points;  // 3D world points along curved relativistic trajectory!
};

struct LhcCalorimeterTower {
  bool is_ecal = true;            // true = PbWO4 ECAL (emerald), false = Brass HCAL (amber-orange)
  double eta = 0.0;
  double phi = 0.0;
  double energy_gev = 0.0;
  std::array<float, 3> base_pos{};
  std::array<float, 3> radial_dir{};
};

struct LhcSummary {
  double sim_time = 0.0;
  double inv_mass_gev = 125.10;     // Reconstructed 4-lepton / event invariant mass M_inv (GeV/c^2)
  double z1_mass_gev = 91.19;       // Leading on-shell Z1 -> l+l- mass (GeV)
  double z2_mass_gev = 27.80;       // Sub-leading off-shell Z2* -> l+l- mass (GeV)
  double total_ecal_gev = 0.0;      // Sum of PbWO4 ECAL electromagnetic energy deposits
  double total_hcal_gev = 0.0;      // Sum of Brass HCAL hadronic jet energy deposits
  double missing_et_gev = 0.0;      // Missing transverse energy (neutrino signature!)
  double lead_pt_gev = 0.0;         // Highest-p_T reconstructed track
  double mean_helix_r_m = 0.0;      // Mean signal cyclotron bending radius in B_z
  int track_count = 0;
  int muon_hits = 0;
  int tower_count = 0;
  bool all_finite = true;
};

/// Exact relativistic cyclotron radius R [m] = p_T [GeV/c] / (0.299792458 * |q| * B_z [T])
[[nodiscard]] double evalRelativisticHelixRadiusM(double pt_gev, int charge, double bz_tesla);
/// Exact Lorentz 4-vector invariant mass M = sqrt((sum E)^2 - |sum p|^2) [GeV/c^2]
[[nodiscard]] double evalInvariantMassGeV(const std::vector<std::array<double, 4>>& four_momenta);
[[nodiscard]] LhcEventScenario parseLhcScenario(const std::string& name);
[[nodiscard]] std::string lhcScenarioName(LhcEventScenario s);

/// Scene 137 (Tab #93): Pure C++26 CERN LHC CMS Detector, 3.8 T Relativistic Solenoid Tracking,
/// ECAL/HCAL Calorimeter Towers & Higgs Boson (H -> 4l, 125.1 GeV) Event Reconstruction Lab!
class LhcHiggsCalorimeter3DSolver {
 public:
  explicit LhcHiggsCalorimeter3DSolver(const LhcConfig& cfg = {});

  void reset(const LhcConfig& cfg);
  void updateLiveControls(const LhcConfig& cfg);
  void triggerNextCollision();
  void step(double dt_frame);

  [[nodiscard]] const LhcConfig& config() const { return cfg_; }
  [[nodiscard]] const LhcSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<LhcTrack3D>& tracks() const { return tracks_; }
  [[nodiscard]] const std::vector<LhcCalorimeterTower>& towers() const { return towers_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string massSpectrumPlotJson() const;

 private:
  void generateEvent();
  void addParticleTrack(ParticleKind kind, int q, double px, double py, double pz, double mass_gev, bool is_signal);

  LhcConfig cfg_{};
  LhcSummary summary_{};
  std::vector<LhcTrack3D> tracks_;
  std::vector<LhcCalorimeterTower> towers_;
};

}  // namespace ms

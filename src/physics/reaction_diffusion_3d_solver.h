#pragma once

#include <string>
#include <vector>

namespace ms {

enum class ReactionDiffusionScenario : int {
  BzSpiralWaves = 0,       // Belousov-Zhabotinsky Oregonator/Barkley Ferroin counter-rotating spiral rotors!
  BzTargetPacemaker = 1,   // BZ excitable concentric pacemaker bullseye chemical waves!
  TuringCoralLabyrinth = 2,// Gray-Scott Turing morphogenesis (F=0.037, k=0.060): 3D brain-coral labyrinth ridges!
  TuringCellMitosis = 3,   // Gray-Scott autocatalytic dividing spots (F=0.029, k=0.062): chemical mitosis!
};

struct ReactionDiffusionConfig {
  ReactionDiffusionScenario scenario = ReactionDiffusionScenario::BzSpiralWaves;
  double feed_f = 0.037;          // Gray-Scott feed rate F (0.010 .. 0.080) or BZ excitability scaling
  double kill_k = 0.060;          // Gray-Scott kill rate k (0.045 .. 0.085)
  double bz_epsilon = 0.022;      // BZ timescale separation epsilon (0.012 .. 0.055; smaller = sharper wavefronts!)
  double diffusion_scale = 1.0;   // Diffusion multiplier (0.5 .. 1.6)
  double relief_height = 0.16;    // 3D sculpted chemical/morphogenesis surface relief height
};

struct ReactionDiffusionSummary {
  double sim_time = 0.0;
  double mean_u = 0.0;
  double mean_v = 0.0;
  double max_u = 0.0;
  double excited_frac = 0.0;      // Fraction of dish in oxidized / active morphogenesis state
  double pattern_variance = 0.0;  // Spatial variance Var(u) measuring Turing symmetry breaking
  double grad_energy = 0.0;       // Mean |nabla u| wavefront / labyrinth complexity
  double dominant_wl_mm = 6.0;    // Characteristic chemical wavelength / Turing stripe spacing (mm)
  int total_steps = 0;
  bool all_finite = true;
};

[[nodiscard]] ReactionDiffusionScenario parseReactionDiffusionScenario(const std::string& name);
[[nodiscard]] std::string reactionDiffusionScenarioName(ReactionDiffusionScenario s);

/// Scene 136 (Tab #92): Pure C++26 Real-Time 2D/3D Chemical Reaction-Diffusion PDE Lab
/// (Belousov-Zhabotinsky Ferroin Excitable Spiral & Target Waves + Gray-Scott Turing Morphogenesis!)
class ReactionDiffusion3DSolver {
 public:
  static constexpr int kNx = 160;
  static constexpr int kNy = 160;
  static constexpr int kHistoryLen = 96;

  explicit ReactionDiffusion3DSolver(const ReactionDiffusionConfig& cfg = {});

  void reset(const ReactionDiffusionConfig& cfg, int warmup_steps = -1);
  void updateLiveControls(const ReactionDiffusionConfig& cfg);
  void seedCatalystDrop();
  void step(double dt_frame);

  [[nodiscard]] const ReactionDiffusionConfig& config() const { return cfg_; }
  [[nodiscard]] const ReactionDiffusionSummary& summary() const { return summary_; }
  // 160x160 GL_RGBA32F live petri dish state: R=u (activator/oxidized Fe3+), G=v (inhibitor/catalyst), B=|grad|, A=1
  [[nodiscard]] const std::vector<float>& dishTexRGBA() const { return dish_rgba_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string phasePlotJson() const;

 private:
  void stepBzSubstep(double dt);
  void stepGrayScottSubstep(double dt);
  void rebuildTextureAndMetrics();

  ReactionDiffusionConfig cfg_{};
  ReactionDiffusionSummary summary_{};

  std::vector<float> u_, v_, u_next_, v_next_;
  std::vector<float> dish_rgba_;
  std::vector<double> probe_u_hist_;
  std::vector<double> probe_v_hist_;
};

}  // namespace ms

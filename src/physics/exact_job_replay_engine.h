// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace ms {

struct ExactJobConfig {
  std::string solver_id = "adaptive_fem_v2";
  std::string material_id = "steel_4340_drivetrain";
  double load_param = 65.0;
  double target_rel_error_pct = 0.5;  // User-specified exact precision target [0.05..5.0%]
  int max_refinements = 6;
  int replay_frames = 24;
};

struct ExactReplayFrame {
  int frame_idx = 0;
  double time_s = 0.0;
  double peak_stress_mpa = 0.0;
  double peak_temp_k = 293.15;
  double max_disp_mm = 0.0;
  double rel_error_pct = 0.0;
};

struct ExactJobResult {
  std::string job_id;
  std::string solver_id;
  std::string material_id;
  double target_error_pct = 0.5;
  double achieved_error_pct = 0.0;
  int refinement_steps = 0;
  int final_dofs = 0;
  double exact_peak_stress_mpa = 0.0;
  double exact_disp_mm = 0.0;
  double exact_safety_factor = 0.0;
  bool target_met = false;
  std::vector<double> convergence_errors_pct;
  std::vector<ExactReplayFrame> replay_frames;
};

/// Dual-Speed Exact Offline Convergence & `.msjob.json` / `.msreplay` Engine:
/// Executes Richardson-extrapolated mesh/timestep refinement until user target error is reached,
/// recording full error convergence history and lightweight keyframe replays for integrated-GPU playback.
class ExactJobReplayEngine {
 public:
  [[nodiscard]] static ExactJobResult runExactJob(const ExactJobConfig& cfg);
  [[nodiscard]] static std::string exportMsJobJson(const ExactJobConfig& cfg, const ExactJobResult& res);
  [[nodiscard]] static std::string exportMsReplayJson(const ExactJobResult& res);
  [[nodiscard]] static ExactJobConfig parseMsJobJson(std::string_view json_text);
};

}  // namespace ms

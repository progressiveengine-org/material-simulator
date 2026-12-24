# Zero-Breakage Integration Bridges for Driving Simulator & Body Simulator

Material Simulator 4.0 packages its validated C++26 multiphysics constitutive kernels into
standalone, header-only, zero-dependency bridge headers under `include/pe_physics_mat/` so that
sibling Progressive Engine projects can adopt them incrementally without altering their build
graphs or risking regressions.

## 1. Driving Simulator (`drivesim-org/driving-simulator.cpp`)

Include `include/pe_physics_mat/drivesim_bridge.h`:

```cpp
#include "pe_physics_mat/drivesim_bridge.h"

auto road = pe_mat::drivesim::evaluateAsphaltPass(115.0, 48.0, 22.0);
auto grip = pe_mat::drivesim::evaluateTireRubberGrip(4200.0, 0.12, 78.0, 1.5);
auto brake = pe_mat::drivesim::stepBrakeDiscThermal(540.0, 185000.0, 42.0, 0.016, false);
auto rail = pe_mat::drivesim::evaluateFrontalCrashRail(1850.0, 17.8, false);
auto diff = pe_mat::drivesim::evaluateDifferentialLoad(620.0, 0.92);
```

- **Viscoelastic Asphalt**: Prony + WLF temperature shift, Miner alligator fatigue & rutting.
- **Tire Rubber**: Ogden + Mullins softening hysteresis and wet/thermal grip peak.
- **Brake Discs**: Ventilated cast-iron vs carbon-ceramic thermal glow up to 950 C, coning & fade.
- **Crash-Box & Diff**: Abramowicz-Jones accordion folds + ISO 6336 bevel gear safety factor.

## 2. Body Simulator (`progressiveengine-org/body-simulator`)

Include `include/pe_physics_mat/bodysim_bridge.h`:

```cpp
#include "pe_physics_mat/bodysim_bridge.h"

auto muscle = pe_mat::bodysim::evaluateOgdenSoftTissue(1.32, 24.0, 9.5, 380.0);
auto femur = pe_mat::bodysim::evaluateCorticalBone(118.0, 2.5, 1.0);
auto burn = pe_mat::bodysim::stepBioheatAndBurn(48.0, 0.1, 45000.0, 0.5);
auto xray = pe_mat::bodysim::evaluateMedicalXray(1, 2.2, 80.0);
```

- **Soft Tissue**: Incompressible Ogden hyperelastic stress & tear risk for muscle, skin, tendon.
- **Cortical Bone**: Carter-Hayes BMD + strain-rate fracture threshold.
- **Bioheat & Burns**: Pennes perfusion + Henriques-Moritz Arrhenius burn degree integral.
- **Medical Radiography**: NIST XCOM Beer-Lambert attenuation & Hounsfield Units (HU).

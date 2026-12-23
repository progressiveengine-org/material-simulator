# Progressive Engine Integration Guide (`pe_materials` & `pe_physics_mat`)

Material Simulator extends **Progressive Engine** (`external/progressive-engine`) strictly through **additive C++26 modules** so that existing downstream projects — **`driving-simulator.cpp`** and **`body-simulator`** — never experience API, ABI, shader, or build breakage.

## 1. Zero-Breakage Architecture Guarantee
- The `external/progressive-engine` git submodule remains **100% unmodified** in Material Simulator (`git diff external/progressive-engine` is verified empty in CI).
- All materials databases, constitutive evaluators, and multiphysics continuum solvers are packaged behind the additive CMake target **`pe_physics_mat`** and single umbrella header `<pe_physics_mat/pe_physics_mat.h>` (`namespace pe::physics_mat`).
- Scene-graph integration (`src/render/pe_scene_bridge.{h,cpp}`) consumes only public `pe_engine` APIs (`fs::Scene`, `fs::Mesh`, `fs::Points`, `fs::LineSegments`, `fs::BufferGeometry`, `fs::Raycaster`, `fs::Renderer`) guarded by `MS_HAS_PROGRESSIVE_ENGINE`.

## 2. Upstream Export Pathways to Sibling Simulators

### A. `drivesim-org/driving-simulator.cpp`
Link `pe_physics_mat` to immediately unlock calibrated vehicle & road material mechanics:
- **Viscoelastic Asphalt Pavement Rutting (`evaluateAsphaltPronyRutting`)**: Generalized Maxwell Prony series with WLF temperature-time superposition predicting seasonal rut depth and bottom-up fatigue cracking under heavy rolling truck axles.
- **Automotive Drivetrain & Differential Strength/Wear (`evaluateGearPairStressWear`)**: Coupled ISO 6336 tooth root bending, Hertzian contact pressure, Blok flash temperature scuffing, Archard sliding wear depth, and Basquin S-N fatigue cycles.
- **Tire Elastomer Hysteresis (`evaluateMullinsRubberUniaxial`)**: Incompressible Neo-Hookean hyperelasticity with Ogden-Roxburgh Mullins cyclic stress softening and rolling hysteresis energy dissipation.

### B. `progressiveengine-org/body-simulator`
Link `pe_physics_mat` to share continuum mechanics and ballistic protection physics:
- **Body Armor & Terminal Impact (`evaluateTerminalImpact`)**: Soft Kevlar/UHMWPE and Level IV SiC ceramic strike faces against small-arms and fragmentation threats.
- **Continuum Fracture & Large-Deformation Soft/Hard Tissue Coupling (`ContinuumFem2DSolver`, `Tet3DPlasticFractureSolver`, `MlsMpm2DSolver`)**: Co-rotational FEM, 3D tetrahedral plasticity/fracture, and MLS-MPM particle impact mechanics.

## 3. Minimal CMake Usage
```cmake
add_subdirectory(external/material-simulator)
target_link_libraries(your_pe_app PRIVATE pe_physics_mat)
```
```cpp
#include <pe_physics_mat/pe_physics_mat.h>

auto rut = pe::physics_mat::evaluateAsphaltPronyRutting(spec);
auto gear = pe::physics_mat::evaluateGearPairStressWear(*steel, *wear, pair);
```

# Material Simulator — System Architecture

## 1. Vision, Dual-Mode Philosophy & Engine Stewardship

Material Simulator is an open-source (`AGPL-3.0-only`), pure **C++26** multiphysics and materials behavior simulator built on **[Progressive Engine](https://github.com/progressiveengine-org/progressive-engine)**.

### 1.1 Dual-Mode Physical Fidelity Contract
Every physical subsystem separates **material constitutive definitions** from **numerical discretization**, allowing the exact same scene and material database to execute in two modes:

1. **Real-Time Mode (`SimulationMode::RealTime`)**:
   - Target hardware baseline: **integrated GPUs** (e.g., Intel TigerLake-LP Iris Xe GT2) and browser WebGL2/WebGPU via Emscripten WASM + pthreads.
   - Uses predictable, mathematically bounded simplifications: GPU-accelerated XPBD, co-rotational tetrahedral FEM, bonded-particle DEM for masonry/debris, lumped/implicit thermal diffusion, simplified shock/fragmentation proxies, and spatial/temporal LOD.
   - Displays live uncertainty/simplification telemetry alongside safety factors, stress tensors, and temperature fields so engineers immediately know what approximation is active.
2. **High-Precision Offline Mode (`SimulationMode::HighPrecision`)**:
   - Target hardware: local CPU/GPU background jobs and high-core/multi-GPU workstations.
   - Runs double-precision (`fp64`) solvers to user-specified residual, mesh-convergence, and energy-conservation tolerances: nonlinear implicit/explicit FEM, MPM/MLS-MPM, state-based Peridynamics, phase-field fracture, shock-capturing hydrocodes (Mie-Gruneisen/Tillotson/JWL EOS), full-wave FDTD/FEM electromagnetism, Particle-in-Cell (PIC) electron beams, and multiscale CPFEM/MD/DFT upscaling.
   - Checkpoints deterministic state snapshots so heavy offline calculations can be paused, resumed, inspected interactively in real time, and compared directly against Real-Time Mode predictions.

### 1.2 Non-Breaking Progressive Engine Stewardship
Material Simulator must **never break** **[DriveSim](https://github.com/drivesim-org/driving-simulator.cpp)** or **[Body Simulator](https://github.com/progressiveengine-org/body-simulator)**. All universal capabilities are designed as additive opt-in libraries that migrate upstream into Progressive Engine once verified:

| Layer | Role | Upstream Reuse Across Ecosystem |
|---|---|---|
| `pe_core` | `ThreadPool` (`parallelFor`), SIMD math, SHA-256, coroutines | Reused as-is |
| `pe_platform` | SDL3/EGL/GLES3, Emscripten WASM/WebGL2 + pthreads, Canvas 2D | Reused as-is |
| `pe_engine` | Scene graph, PBR materials, MRT, raycasting, float textures | Extended non-breaking |
| `pe_i18n` | Automatic locale detection, Unicode/bidi text formatting | Reused with `l10n/` isolation |
| `pe_rhi_webgpu` *(additive)* | Unified `webgpu.h` (wgpu-native/Dawn + `emdawnwebgpu`) compute & storage buffers with automatic WebGL2/GLES3 fallback | Benefits DriveSim, Body Simulator, Material Simulator |
| `pe_materials` *(new, additive)* | Provenance-backed SI material registry, constitutive models, temperature/rate/humidity-dependent property evaluators | Shared across vehicles (asphalt/tires/metals), tissues, structures |
| `pe_physics_mat` *(new, additive)* | Unified multiphysics solver graph: XPBD, nonlinear FEM, MPM, bonded DEM, phase-field/peridynamics fracture, wear/fatigue, thermal, blast/fluid FSI, EM/PIC | Drives Material Simulator; best real-time modules migrate to DriveSim (asphalt, drivetrain, crash damage) & Body Simulator (soft/hard tissue trauma) |
| `pe_gi` & `pe_fluids` *(additive)* | Hybrid BVH ray-traced GI/caustics, optical dispersion (glass/plasma/phosphor), non-Newtonian & compressible FSI | Shared rendering/fluid core |

---

## 2. Universal Constitutive Material Architecture (`pe_materials`)

Every material is defined by a composable, provenance-tracked SI parameter bundle (`MaterialSpec` + optional constitutive extension blocks) calibrated from peer-reviewed literature (`research/extracted/`) and open reference databases (NIST, Materials Project, OpenKIM, Eurocodes, ASTM, MIL-STD):

1. **Elastic & Hyperelastic Laws**:
   - Isotropic Hooke, orthotropic/anisotropic stiffness tensor `C_ijkl` (timber grain, rolled sheet metal, composite laminates, paper machine/cross direction).
   - Finite-strain hyperelasticity: Neo-Hookean, Mooney-Rivlin, Ogden, Arruda-Boyce, Yeoh + Mullins softening and Prony-series viscoelasticity (rubbers, tires, polymers, asphalt binder).
2. **Plasticity, Rate Sensitivity & Porous/Frictional Yield**:
   - `J2` von Mises plasticity with isotropic/kinematic hardening, **Johnson-Cook** strain/strain-rate/thermal softening, **Zerilli-Armstrong** (BCC/FCC metals), **Gurson-Tvergaard-Needleman (GTN)** void nucleation/growth.
   - Pressure-sensitive brittle/granular models: **Mohr-Coulomb**, **Drucker-Prager**, **Concrete Damaged Plasticity (CDP)**, **Karagozian & Case (K&C)** concrete, **Johnson-Holmquist (JH-2)** ceramic comminution & bulking.
3. **Fracture, Spallation & Fragmentation**:
   - Griffith/Irwin `K_Ic` & `G_c`, Cohesive Zone Models (CZM) for brick-mortar joints and laminate delamination, **Phase-Field Fracture** for arbitrary 3D crack initiation and branching (soda-lime/tempered glass, ceramics, concrete), **Peridynamics** for fragmentation, and **Mott fragmentation statistics** + Grady spall criteria for HE shells and ballistic impacts.
4. **High-Pressure Equations of State (EOS)**:
   - **Mie-Gruneisen** Hugoniot EOS for shocked metals/ceramics, **Tillotson** EOS for hypervelocity vaporization/expansion, **Jones-Wilkins-Lee (JWL)** EOS for high-explosive detonation products, and ideal/real-gas EOS for blast waves and plasma.
5. **Wear, Cyclic Fatigue & Environmental Degradation**:
   - **Archard adhesive/abrasive wear** law, Hertzian subsurface rolling-contact fatigue, **S-N / Basquin / Coffin-Manson** stress/strain-life, **Paris-Erdogan** fatigue crack growth, Miner cumulative damage, moisture softening (paper/timber/soil), and electrochemical corrosion/oxidation kinetics.
6. **Thermal, Phase-Change, Molding & Manufacturing**:
   - Temperature-dependent `k(T)`, `c_p(T)`, `alpha(T)`, Stefan enthalpy melting/solidification/vaporization, Beer-Lambert optical/laser absorption, Oxley/Merchant chip-formation cutting mechanics (5-axis CNC), solder wetting/intermetallic growth (`Sn-Ag-Cu`, `Sn-Pb`), and Arrhenius pyrolysis/combustion/pyrophoric spark oxidation.
   - Bulk metal forming & press mechanics (upsetting, forging, stamping, V-die sheet bending, springback, Forming Limit Diagrams `FLD`, die stress/wear), **High-Pressure Die Casting (`HPDC`) & Polymer Injection Molding** (non-Newtonian Cross-WLF / molten alloy mold filling, air entrapment/porosity, solidification shrinkage, hot tearing, thermal die checking), and **Vacuum Tables & Vacuum Thermoforming** (atmospheric differential clamping `Delta P <= 101.3 kPa`, gasket compression, slip/lift-off threshold, heated polymer drape thinning).
7. **Electromagnetic, Optical & Electronic**:
   - Frequency-dependent complex permittivity `epsilon(omega)`, permeability `mu(B, H)` with **Jiles-Atherton** ferromagnetic hysteresis, electrical conductivity `sigma(T)`, Lorentz forces, Richardson-Dushman thermionic emission, electron-beam optics, and phosphor cathodoluminescence spectra.

---

## 3. Flagship Showcase Modules & Scene Architecture

Each engineering domain is structured as a modular sub-simulator sharing one core engine:

1. **Architecture, Civil & Geotechnical Showcase (`showcase_architecture`)**:
   - Discrete brick/mortar assemblies, reinforced concrete slabs/columns, timber log cabins, wooden beds/frames, cantilever balconies, foundation piles in layered elasto-plastic soil, bridges, skyscrapers, and viscoelastic-viscoplastic asphalt under heavy axles.
   - Live inspection overlays: per-brick compressive/tensile/shear stress, utilization ratio, safety factor `SF = strength / stress`, crack-opening width, and sequential progressive collapse dynamics.
2. **Ballistics & Armor Showcase (`showcase_ballistics`)**:
   - Parametric projectile library (caliber, mass, nose ogive, jacket/core/penetrator alloy, muzzle velocity, spin rate, aerodynamic drag `C_d(M)`, HE filler & fuse) + full exterior ballistics trajectory solver.
   - Parametric armor assemblies (soft Kevlar/UHMWPE vests, ceramic/composite SAPI plates, RHA steel, spaced/sloped plates, Chobham/NERA, ERA, full tank hull & turret assemblies) tested at arbitrary obliquity and range with spall cones, sparks, and secondary fragments.
3. **Automotive & Mechanical Engineering Showcase (`showcase_automotive`)**:
   - Parametric involute gears, inter-axle differentials, transmission shafts, splines, rolling bearings, brake discs, and cylinder blocks.
   - Solves torque load paths, tooth root bending & Hertz contact pressure, sliding friction heating, thermal distortion, Archard surface wear, and multi-million-cycle fatigue life.
4. **Hydraulic Press, Molds, Casting & Industrial Machine Shop (`showcase_press_machines`)**:
   - **Multi-Hundred-Ton Hydraulic Press & Virtual UTM**: Configurable platen tonnage (`10 t` to `2,000+ t`), speed, and interchangeable dies (flat anvil, V-die, punch, shear, extrusion) crushing arbitrary solids and assemblies with live **crack-initiation forecasts**, elastic/plastic **bending and buckling**, real-time force-displacement curves, explosive brittle shatter (glass, hardened bearing steel, ceramics), ductile barreling/heating (copper, aluminum, mild steel), and progressive crushing (bricks, concrete, timber, stacked paper).
   - **Press Molds, Die Casting & Injection Molding**: Mold cavity design for high-pressure die casting (`AlSi9Cu3`/`Zamak` into `H13` tool steel) and polymer injection/compression molding — simulating melt filling (`pe_fluids`), air venting/porosity, Stefan solidification shrinkage, warpage, hot-tearing crack forecasts, and mold stress/thermal fatigue.
   - **Vacuum Tables, Sheet Bending, 5-Axis CNC, Laser & Soldering**: Atmospheric vacuum clamping tables/chucks (seal force vs cutting-force slip prediction), vacuum thermoforming of heated plastic sheets over 3D molds, press-brake sheet bending with K-factor & springback, 5-axis CNC end-milling, continuous/pulsed laser cutting/welding, and soldering iron flux/wetting/PCB thermal limits.
   - **Fragile, Soft & Fibrous Materials**: Glass/ceramic shatter lab, elastomer tire/seal compression, paper creasing/tearing/wetting, and multi-strand Cosserat rope braiding & snapping.
5. **Electromagnetism & Working CRT Television Benchmark (`showcase_em_crt`)**:
   - Coupled magnetostatics/FDTD + electron-gun PIC simulation of a complete working **Cathode-Ray Tube Television**: heated filament, Wehnelt control grid, electrostatic focusing anodes, horizontal/vertical magnetic deflection yoke coils, evacuated glass funnel/faceplate mechanical stress, shadow mask thermal doming, and phosphor emission rendering an actual live raster image.
6. **Multiscale Atomistic & Quantum Bridge (`showcase_quantum`)**:
   - Crystal Plasticity FEM (CPFEM) grain aggregates, classical Molecular Dynamics (`EAM`/`MEAM`/`ReaxFF` reactive chemistry), and Density Functional Theory (`DFT`/Tight-Binding) parameter pipelines exporting verified elastic tensors, phase transitions, band gaps, and reaction barriers directly into `pe_materials`.

---

## 4. Web-First Responsive UI & Automatic Localization

- **Primary Phase 1/2 Target**: Emscripten WebAssembly (`WASM + pthreads` via `web/sw.js` COI/COEP) + WebGL2 (automatic upgrade to WebGPU when available).
- **Desktop + Smartphone + High-Zoom Ergonomics**:
  - Layout uses CSS container queries, relative `rem` typography, collapsible drawers, pointer/touch orbit-pan-inspect gestures, and explicit verification at **100%, 150%, 200%, 300%, and 400% zoom** as well as portrait/landscape smartphone viewports so controls never clip or overlap the 3D viewport.
- **Automatic Multilingual Support**:
  - Runtime reads user browser/OS locale (`navigator.languages` / `pe_i18n`) and loads `l10n/ui/<lang>.json`, falling back seamlessly to `l10n/ui/en.json`.
  - Technical repository content outside `l10n/` remains strictly English-only (positive Latin allowlist enforced by local git hooks and GitHub Actions CI).

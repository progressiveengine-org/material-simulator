# Material Simulator

[![License: AGPL-3.0-only](https://img.shields.io/badge/License-AGPL_3.0_only-blue.svg)](LICENSE)
[![C++26](https://img.shields.io/badge/C%2B%2B-26-00599C.svg)](#quick-start-native)
[![Engine: Progressive Engine](https://img.shields.io/badge/Engine-Progressive%20Engine-orange.svg)](https://github.com/progressiveengine-org/progressive-engine)

An open-source (`AGPL-3.0-only`), pure C++26 multiphysics and materials behavior simulator built on **[Progressive Engine](https://github.com/progressiveengine-org/progressive-engine)**.

Material Simulator is the third flagship project in the Progressive Engine ecosystem alongside **[DriveSim](https://github.com/drivesim-org/driving-simulator.cpp)** and **[Body Simulator](https://github.com/progressiveengine-org/body-simulator)**. Every universal physics, rendering, and compute advancement developed here is designed to flow back cleanly into Progressive Engine without breaking existing projects.

## Core Capabilities & Design Goals

1. **Dual-Mode Execution (Real-Time + Arbitrary-Precision Offline)**:
   - **Real-Time Mode**: Runs interactively even on integrated graphics (e.g., Intel Iris Xe) using bounded, predictable physical simplifications, GPU compute, and adaptive LOD.
   - **High-Precision Offline Mode**: Computes verifiable engineering predictions to user-specified tolerances using 64-bit continuum FEM, MPM/MLS-MPM, DEM, phase-field fracture, hydrocode shock EOS, FDTD/PIC electromagnetism, and multiscale atomistic/quantum bridging.
2. **Universal Material Coverage**:
   - Metals and engineering alloys, fired brick/mortar/masonry, concrete and rebar, rock/soil/asphalt, orthotropic timber/wood, annealed/tempered/laminated glass, technical ceramics, polymers and vulcanized rubbers, paper/cardboard/cellulose, aramid/UHMWPE/carbon fibers and ropes, energetic materials, liquids, gases, and plasmas.
3. **Flagship Sub-Simulators & Engineering Showcases**:
   - **Architecture & Structural Collapse**: Per-brick pressure, shear, crack/bending forecasts, and safety-factor heatmaps, progressive failure and realistic collapse, foundation piles, wooden log cabins, balcony slab thickness, bridges, skyscrapers, and asphalt pavement damage under heavy vehicles.
   - **Hydraulic Press, Molds & Industrial Machines Lab**: Multi-hundred-ton hydraulic presses crushing arbitrary objects with live stress-strain/crack/buckling forecasts, press brakes (bending & springback), stamping/forging dies, high-pressure die casting & polymer injection molding (melt filling, solidification shrinkage, porosity, hot tearing), vacuum tables/chucks & vacuum thermoforming, 5-axis CNC milling, laser cutting/ablation, and soldering iron metallurgy.
   - **Armor & Ballistics Lab**: Full spectrum of projectiles (caliber, shape, mass, alloy, spin, exterior/terminal ballistics, AP/APFSDS/HEAT/HE/HESH) against all modern armor systems (body armor, RHA steel, ceramic/composite Chobham, NERA, ERA, sloped tank hulls) with realistic spallation, fragmentation, and sparks.
   - **Automotive & Mechanical Engineering**: First AGPL-3.0-only open simulator for computing strength, Hertzian contact stress, Archard wear, S-N/Paris fatigue, and thermal heating of inter-axle differentials, gearboxes, shafts, and engine blocks.
   - **Fragile, Soft & Fibrous Materials**: Brittle glass/ceramic fracture and crack branching, elastomer/rubber mechanics, paper/cardboard folding & tearing, and Cosserat-rod fibrous ropes/cables.
   - **Full Multiphysics to Quantum Physics**: Coupled electromagnetism, magnetism, electron-beam PIC optics (benchmark: a complete physically simulated working **CRT television**), reactive chemistry, crystal plasticity, molecular dynamics, and ab-initio quantum/DFT upscaling.
4. **Web-First Cross-Platform UI with Automatic Localization**:
   - First-phase app target is a responsive WebAssembly + WebGL2/WebGPU web application built primarily for desktop computers while gracefully supporting smartphones and high browser display zoom (`100%-400%`).
   - UI language is automatically selected from the user's browser/OS locale via `pe_i18n`, with localized user-facing strings isolated under `l10n/`.
5. **Strict English-Only Repository Policy**:
   - All source code, comments, documentation, filenames, commit titles, commit bodies, issues, and PR metadata use strictly English/Latin script (validated automatically by `tools/check_english_only.py`, local `.githooks`, and GitHub Actions CI, permitting standard Latin diacritics in proper names and citations).

## Project Layout

- `external/progressive-engine/` — Progressive Engine git submodule (`C++26`, native SDL3/GLES3 + WebAssembly/WebGL2)
- `docs/` — System architecture, 8-phase roadmap, 16-domain literature taxonomy, 30 TB Google Drive vault guide, and KoiCompute subagent workflow guide
- `src/` — Core physical invariants, constitutive material catalog, and multiphysics solvers
- `tests/` — Unit tests enforcing thermodynamic invariants, wave-speed bounds, and solver verification benchmarks
- `tools/` — English-only CI validator, git hooks, multi-source literature harvesters, PDF/XML chunkers, and Google Drive rolling-buffer vault sync
- `research/` — 16-domain machine-readable taxonomy, open-access corpus catalog, paywall acquisition wishlist, and verbatim-verified extracted material parameter tables (raw PDFs/XMLs/datasets live externally in the 30 TB Google Drive vault)
- `l10n/` — Isolated directory for UI and tutorial localizations
- `web/` — WebAssembly + responsive desktop/mobile/high-zoom frontend assets

## Quick Start (Native)

```bash
git clone --recursive https://github.com/progressiveengine-org/material-simulator.git
cd material-simulator
./tools/install_hooks.sh

cmake -B build -G Ninja -DMS_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Documentation

- [System Architecture](docs/ARCHITECTURE.md)
- [8-Phase Milestone Roadmap](docs/ROADMAP.md)
- [16-Domain Literature Taxonomy & Open-Access Policy](docs/LITERATURE_TAXONOMY.md)
- [30 TB Google Drive Research Vault & Buffer Sync](docs/GDRIVE_VAULT_SYNC.md)
- [KoiCompute Subagent & Workflow Optimization Guide](docs/KOICOMPUTE_SUBAGENT_GUIDE.md)

## License

Licensed under the **GNU Affero General Public License v3.0 only** (`AGPL-3.0-only`). See [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md).

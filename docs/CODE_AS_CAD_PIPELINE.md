# Code-as-CAD Photorealistic Asset & GLB Verification Pipeline

Material Simulator 8.0 adopts the **Code-as-CAD + Deterministic GLB Verification** methodology demonstrated by [`alexeyw/renault-ft-by-code`](https://github.com/alexeyw/renault-ft-by-code) (MIT License) and pairs it directly with **Progressive Engine's native `fs::gltf::parseGlb` / `fs::gltf::buildObject` pipeline** (`external/progressive-engine/src/engine/gltf.h`).

## Why Code-as-CAD Fits Material Simulator

High-detail industrial machines (500-ton hydraulic presses, 5-axis CNC spindles, differential gearboxes, diesel blocks, and museum-accurate armored hulls such as the Renault FT-17) traditionally require months of manual 3D sculpting and ship opaque binary meshes. Writing each machine as parametric Python/Blender scripts solves this cleanly:

1. **Zero external copyrighted pixels**: All geometry (bevels, fillets, rivets, cast-iron foundry lettering, gussets, bolt heads) and PBR maps (Base Color, Normal, packed ORM Occlusion/Roughness/Metallic, dust, edge-chipping wear) are synthesized deterministically from code.
2. **One-line parametric edits**: Changing wall thickness, paint palette, armor plate slope, or part serial numbers modifies only the affected GLB bufferViews (`tools/cad/verify_glb_asset.py diff old.glb new.glb`).
3. **Photo-Silhouette IoU Verification**: Reference orthographic/museum photographs can be checked against projected model silhouettes (`IoU >= 0.96`) before exporting to `.glb`.
4. **Direct Live Import into Progressive Engine 3D + Sparse CSR FEM**:
   - Progressive Engine's built-in `fs::gltf::parseGlb()` and `fs::gltf::buildObject()` decode self-contained `.glb` files (including packed ORM metallic-roughness + normal + albedo textures) directly in WebAssembly WebGL2.
   - Drag-and-drop any `.glb` (for example `renault-ft.glb` from `alexeyw/renault-ft-by-code`) or Binary `.stl` into **Tab 39 (`3D Sparse CSR FEM & 2-Way Destruction`)** to render it live in PBR 4.0 / 4-View CAD / X-Ray / FLIR / Photoelastic modes and run real 3D Sparse CSR Tet4/Tet10 FEM + Modal Eigenvalue analysis on its bounding envelope.

## Validating GLB Assets in CI

```bash
python3 tools/cad/verify_glb_asset.py inspect path/to/renault-ft.glb
python3 tools/cad/verify_glb_asset.py diff baseline.glb modified.glb
```

## Planned Parametric Code-as-CAD Machine Generators

- **500-Ton 4-Column Hydraulic Press** (cast-iron crown, chrome tie-rods, hydraulic manifold, dial gauge, platen bolsters)
- **5-Axis CNC Machining Center Spindle & Rotary Trunnion** (HSK-A63 taper, coolant nozzles, chip enclosure)
- **Museum-Scale Riveted & Modern Composite Armored Hulls** (Renault FT-17 riveted armor plates + modern NERA/ERA MBT hull cutaways)
- **Automotive Differential & 6-Speed Cutaway Gearbox** (involute helical gears, tapered roller bearings, cast aluminum housing)

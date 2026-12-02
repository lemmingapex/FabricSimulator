# Roadmap: ideas for what's next

Roughly ordered by value for effort. Each one names where in the code it would go.

## Physics
- **Strain limiting** (Provot 1995): after each step, pull back springs stretched more than ~10%. It removes the
  "rubber sheet" look at low stiffness and is cheap. It would be a pass in `Simulation::step` next to tearing.
- **Position-based dynamics / XPBD solver**: an alternative to force-based integration that is stable at any step
  and needs no stiffness tuning. It could be an `Integrator` that projects constraints instead of evaluating forces.
- **Triangle–point and edge–edge self-collision** with continuous collision detection, so thin cloth cannot pass
  through itself between particles.
- **Dihedral-angle bending** (Bridson et al. 2003) instead of bend springs: bending that does not depend on the mesh.
- **Anisotropic materials**: different stiffness along warp and weft. `ClothSpec` already separates rows from columns.
- **Rigid bodies**: let the balls be pushed back by the cloth (two-way coupling), starting with dynamic spheres.
- **Pressure**: give closed meshes internal pressure so the jelly lattice surface becomes a balloon or pillow.
- **Better wind**: a coarse grid fluid or curl noise for turbulence; occlusion so the cloth shelters itself.
- **Run physics off the main thread**: move the WebAssembly simulation into a Web Worker so heavy scenes never
  stutter the UI; buffers can be shared with `SharedArrayBuffer` (needs cross-origin isolation headers).
- **WebGPU compute**: run springs and integration on the GPU for very large cloth (100k+ particles).
- **WebAssembly SIMD and threads**: `-msimd128` for the spring loop; pthreads for parallel force accumulation.

## Simulation features
- **Scene files**: load scenarios from JSON/TOML (cloth size, pins, colliders, materials) instead of C++.
- **Mesh import**: build cloth from an arbitrary OBJ triangle mesh (springs from edges and opposite vertices).
- **Seams and stitching**: join separate panels, the first step towards garments.
- **Recording and replay**: save the state each frame, then scrub through time with a timeline slider.
- **Checkpoint / restore** of `Simulation` state, which is also useful for regression tests.

## Rendering and UI
- **Fabric textures**: UV coordinates from the grid, woven normal maps, printed patterns (a flag image).
- **More material sliders**: damping, mass and bend stiffness on their own (overall spring stiffness is already
  in the panel via `Simulation::setStiffnessScale`).
- **Energy and strain plots**: a small live chart in the HUD.
- **Video export**: record the canvas with `MediaRecorder` to WebM.
- **Scene editor**: drag colliders and pins around in the page.

## Engineering
- **Browser tests in CI**: drive the built site with Playwright (headless Chrome) to check rendering, picking and
  links, and compare golden screenshots.
- **Regression baselines**: record per-scenario energy curves and fail CI if they drift.
- **Fuzzing** the scenario builders and the bindings (libFuzzer).
- **PWA**: offline support and "install to home screen".

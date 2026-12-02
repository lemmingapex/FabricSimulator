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
- **Parallelism**: split the spring loop by colour (graph colouring) or use per-thread force buffers, and
  parallelise the CG dot products. `std::execution::par` or OpenMP behind a build flag.

## Simulation features
- **Scene files**: load scenarios from JSON/TOML (cloth size, pins, colliders, materials) instead of C++.
- **Mesh import**: build cloth from an arbitrary OBJ triangle mesh (springs from edges and opposite vertices).
- **Seams and stitching**: join separate panels, the first step towards garments.
- **Recording and replay**: save the state each frame, then scrub through time in the GUI.
- **Checkpoint / restore** of `Simulation` state, which is also useful for regression tests.

## Rendering and UI
- **Modern OpenGL or a WebGL build**: a shader pipeline (GLFW + GL 3.3 core) with a fabric texture, normal
  mapping and soft shadows. Or compile the core to WebAssembly and run it in a browser.
- **Dear ImGui panel** for live sliders: stiffness, damping, wind strength and direction, tear strain.
- **Energy and strain plots** in the HUD (the data is already in `fabricsim --csv`).
- **Video export**: pipe `--screenshot` frames to ffmpeg, or add a `--record` mode.

## Engineering
- **Golden-image tests**: compare `--screenshot` output with reference images in CI (Linux with Xvfb).
- **Regression baselines**: keep `fabricsim --csv` energy curves for each scenario and fail if they drift.
- **Fuzzing** the option parser and the scenario builders (libFuzzer).
- **Packaging**: `cmake --install`, a Homebrew formula, prebuilt release binaries from CI.

# Changelog

## 3.0.0

The simulator now runs in the browser.

### Web app
- The C++ physics core is compiled to WebAssembly with Emscripten (embind bindings in `src/wasm/`) and rendered
  with three.js in a Vite + TypeScript app (`web/`).
- Physically based fabric with sheen, soft shadow maps, two-sided cloth colours, beads and links for ropes and
  chains, springs/particles views and strain heat-map.
- Drag the cloth with mouse or touch; orbit, pan and zoom with OrbitControls; a control panel for every setting
  (a bottom sheet on phones), Space to pause; shareable links that restore scene, variant, resolution,
  integrator, seed, spring stiffness and view; PNG and OBJ downloads.

### Core
- New `DisplayMesh`: GPU-ready buffers (Loop-subdivided surface, normals, strain colours, spring lines, pins),
  unit tested.
- `MeshIO::toObj` for in-browser export.
- `Simulation::setStiffnessScale`: scale every spring relative to the scene's own stiffness (×¼ to ×4 in the
  panel); stiffening shrinks the time step by √scale so explicit integrators stay stable.
- Jelly scene retuned to wobble and settle in view rather than bounce away.

### Removed
- The GLUT desktop viewer, the `fabricsim` command-line tool, command-line option parsing, and `Mat4` (three.js
  owns the camera now).

### Engineering
- 86 native unit tests, a Node smoke test of the WebAssembly module, and CI that builds and smoke-tests the web
  app and deploys it to GitHub Pages.

## 2.0.0

### Physics
- Mass-spring model with structural, shear and bend springs, spring damping, gravity, linear air drag,
  aerodynamic surface forces and smooth, seeded wind gusts.
- Integrators: Forward Euler, Symplectic Euler, Trapezoidal, Velocity Verlet, RK4, adaptive RK45
  (Dormand–Prince) and implicit Euler (Baraff–Witkin, conjugate gradient).
- Colliders: spheres (static or animated), planes and boxes, with friction. Optional particle self-collision.
- Tearing: springs break past a strain limit and the adjacent triangles open up.
- Kinematic pins, a sinusoidal driver and mouse grabbing, all driven by simulated time.

### Scenes
- Classic cloth (five pin styles), curtain and wrecking ball, flag, tablecloth, drape, tearing, trampoline,
  jelly cube, rope and rope bridge, pendulum and double pendulum, seeded random chain.

### Viewer (desktop, removed in 3.0)
- Smooth surfaces: render-time Loop subdivision of the simulation mesh, per-pixel GLSL lighting with a fabric
  sheen (fixed-function fallback), and 4× multisample anti-aliasing.
- Floor shadows, springs and particles views, strain heat-map, HUD and help overlay.
- Pause and single step; live changes of integrator, time step, playback speed and resolution.
- OBJ export of the current frame; `--screenshot` renders a frame without interaction.

### Tools
- `fabricsim` headless runner: OBJ and OBJ-sequence export, CSV diagnostics, benchmark, exit status 2 on instability.
- Named command-line options plus a positional `[Step Size] [System Size] [Integrator]` shorthand.

### Engineering
- C++17 physics core with no OpenGL dependency; no allocation in the step loop. No third-party libraries:
  `Vec3` and `Mat4` in the core cover both the physics and the camera.
- 88 unit tests and CTest smoke tests for every scenario; CMake build with presets (release, debug, sanitize,
  headless); GitHub Actions CI on Linux, macOS and Windows.
- Docs: README, docs/PHYSICS.md, docs/ARCHITECTURE.md, docs/ROADMAP.md.

# Changelog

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

### Viewer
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

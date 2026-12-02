# Architecture

```
                 ┌──────────────────────── src/core (no OpenGL, no dependencies) ────────────────────────┐
                 │                                                                                         │
 Options ───────►│  Scenarios ──builds──► Simulation ──owns──► ParticleSystem   (particles, springs,      │
 (CLI parsing)   │   (catalogue)            │   │                    ▲            triangles, forces)      │
                 │      │                   │   └──owns──► Integrator (7 kinds) │                          │
                 │      └─uses─► Builders   └──owns──► Colliders (variant)      │                          │
                 │                (cloth, lattice, rope)          MeshIO (OBJ export), Subdivision (Loop)  │
                 └──────────────▲──────────────────────────────▲───────────────────────────────────────────┘
                                │                              │
          src/app: FabricSimulator (GLUT)          src/cli: fabricsim (headless)        tests/: run_tests
          main.cpp  input, HUD, timing             benchmark, CSV, OBJ sequences
          Renderer  smooth surface, shader, shadows
          Camera    arcball, picking (core Mat4)
```

The rule is that **`src/core` never includes OpenGL**, and the project has no third-party libraries. That's why the physics can be unit tested,
run in CI without a display, and reused by the headless tool. The GUI turns `fabric::Vec3` into floats when it
fills its vertex arrays.

## One simulation step

`Simulation::step()` with time step *h*:

1. **Kinematics**: each pinned or grabbed particle gets `v = (target(t+h) − x)/h`.
2. **Integrate**: `integrator->step(system, t, h)`. Kinematic particles have zero inverse mass, so they move in a straight line.
3. **Snap** kinematic particles exactly onto their targets.
4. **Animate colliders**: spheres with a `path` move to `path(t+h)` and record their velocity.
5. **Collisions**: project particles out of colliders, then apply the velocity response and friction.
6. **Self-collision** (optional): spatial-hash particle separation.
7. **Tearing** (optional): break over-stretched springs and tear the adjacent triangles.
8. **Bookkeeping**: advance time, check for non-finite or runaway state (`exploded()`), record `StepStats`.

`Simulation::advance(seconds)` runs as many fixed steps as fit, with an accumulator. It caps the number of steps
per call so a slow frame cannot spiral.

## Performance notes

- No allocation in the hot path. Integrators own their scratch `State`s, and force evaluation writes into
  caller-provided buffers.
- Structure of arrays: positions and velocities are separate contiguous `std::vector<Vec3>` arrays.
- `Vec3` and `Mat4` are header-only, so everything inlines. The camera uses the same `Vec3`/`Mat4` as the
  physics, so nothing converts between math types.
- Vertex normals are accumulated in one pass over the triangles, and drawing uses `glDrawElements` on vertex arrays.
- The implicit solver is matrix-free: one symmetric 3×3 block per spring, no sparse matrix assembly.

Measure with `build/release/fabricsim --benchmark`.

## Smooth rendering

The simulation mesh is deliberately coarse (cost grows with particle count, and finer meshes need smaller time
steps). For display only, `Renderer` refines it with **Loop subdivision** (`core/Subdivision.h`). The edge
tables and sparse stencil weights are built once per topology. The renderer hashes the intact triangles, so the
stencils are rebuilt only after tearing or a scene change. Each frame then just maps positions, and strain colours,
through the stencils. Two levels turn each triangle into 16 and round off silhouettes, folds and torn edges. The
level is capped so the refined mesh stays under about 400k triangles.

Lighting runs per pixel in a small GLSL 1.20 shader. It uses wrapped diffuse light plus a faint grazing-angle
sheen, so the surface reads as fabric rather than plastic, and it has none of the triangle-shaped streaks that
per-vertex (Gouraud) lighting leaves. If shaders are unavailable, the renderer falls back to fixed-function
lighting. The window asks for 4× multisampling to smooth edges and falls back if the display can't provide it.

## Extending

### Add a scenario

1. Write a `Simulation build(const ScenarioOptions&)` function in `src/core/Scenarios.cpp`. Use `buildCloth`,
   `buildLattice`, `buildRope`, or `ParticleSystem::addParticle/addSpring/addTriangle` directly.
2. For physical units, call `useRealWorldForces(sim, fabric, particleMass, seed, refScale)`. It sets gravity,
   drag and aerodynamics, plus a time step that is stable for the resolution.
3. Add colliders with `sim.colliders().push_back(SphereCollider{...})`, `PlaneCollider`, or `BoxCollider`.
4. Set `sim.hints()`: camera centre and distance, and the variant name shown in the HUD.
5. Register it in `scenarios()` with a key, title, description, variant names and default resolution.

`Scenarios.EveryVariantRunsStably` and `Scenarios.EveryScenarioWorksWithTheImplicitSolver` then check it
automatically, CTest gets a smoke test once you add its key to `CMakeLists.txt`, and the GUI picks it up by number.

### Add a force

Add parameters to `ForceSettings` and accumulate the force inside `ParticleSystem::computeAccelerations`.
The array holds forces until the final loop divides by mass. If the force is stiff, also add its Jacobian to
`ImplicitEuler::step` and `ImplicitEuler::multiply`. Otherwise it is treated explicitly there automatically.

### Add an integrator

Subclass `Integrator`, implement `name()`, `description()` and `step()`, keep scratch buffers as members, set
`evaluations_` and `iterations_`, and register it in `integratorNames()` and `makeIntegrator()`. Add it to
`Integrators.ConvergenceOrders` with its expected order.

### Add a collider shape

Add a struct to the `Collider` variant in `Colliders.h`. Handle it in `findContact` and `signedDistance`, and in
`Renderer::drawColliders` and `Renderer::drawShadows`.

## Testing

`tests/TestFramework.h` is a tiny harness: `TEST`, `CHECK`, `CHECK_EQ`, `CHECK_NEAR`, `REQUIRE`.
`build/release/run_tests <filter>` runs the tests whose name contains the filter. The suite covers:

| File | What it checks |
|---|---|
| `test_forces.cpp` | vector math, each force in isolation, momentum conservation, energy formulas, wind, aerodynamics |
| `test_integrators.cpp` | convergence orders, exact free fall, energy drift or damping per method, implicit stability, factory names |
| `test_geometry.cpp` | builder topology and rest lengths, normal orientation, every collider's projection and friction |
| `test_simulation.cpp` | pins, driver, grabbing, picking, tearing, self-collision, fixed-step accumulator, explosion detection, determinism |
| `test_mat4.cpp` | rotations, lookAt, perspective, inverse, picking-ray round trip, OpenGL memory layout |
| `test_subdivision.cpp` | Loop subdivision counts, flatness, partition of unity, boundary rules, orientation, torn meshes |
| `test_scenarios.cpp` | every scenario and variant runs stably, pin-style counts, CLI parsing, OBJ export |

The `sanitize` preset runs the suite under ASan and UBSan. CTest also runs every scenario
headless as a smoke test. CI (`.github/workflows/ci.yml`) builds and tests the release preset on Linux and
macOS, runs the sanitizers on Linux, and builds the headless preset with MSVC on Windows.

## Build system

CMake is the only build system. `CMakeLists.txt` lists every source file explicitly, and `CMakePresets.json`
defines the `release`, `debug`, `sanitize` and `headless` configurations, each built in `build/<preset>`. When you
add a source file, add it to `CMakeLists.txt`.

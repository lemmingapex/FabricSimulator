# Architecture

```
 Browser ───────────────────────────────────────────────────────────────────────────────────────────────
   web/src/main.ts         app state, control panel, shareable URL (#s=flag&v=1&...), main loop
   web/src/viewer.ts       three.js scene: cloth meshes, springs/particles views, beads, colliders, shadows
   web/src/interaction.ts  grab-and-drag on the cloth (mouse/touch); everything else goes to OrbitControls
   web/src/fabric.ts       typed loader for the module + zero-copy views into WebAssembly memory
        │  embind calls (Sim.load / advance / updateDisplay / pick / grab ...)
        ▼
   src/wasm/bindings.cpp   the `Sim` class exposed to JavaScript (compiled with Emscripten)
        │
 ───────┼────────────────────────── src/core: C++17, no platform or third-party dependencies ────────────
        ▼
   Scenarios ──builds──► Simulation ──owns──► ParticleSystem   (particles, springs, triangles, forces)
    (catalogue)            │   │
        │                  │   └──owns──► Integrator (7 kinds)
        └─uses─► Builders  └──owns──► Colliders (variant)
                 (cloth, lattice, rope)

   DisplayMesh  Simulation → flat float buffers (Loop-subdivided surface, normals, strain colours, lines, pins)
   MeshIO       OBJ export            Subdivision  Loop subdivision stencils

 tests/  native unit tests of src/core          web/scripts/smoke.mjs  every scenario through the wasm in Node
```

The physics core is plain C++17 with no platform code, so the same sources are unit tested natively (with
sanitizers) and compiled to WebAssembly for the browser. Everything geometric, including subdivision, normals
and strain colours, happens in `DisplayMesh` in C++, where it is tested. The TypeScript side only uploads buffers
and draws them.

## A frame in the browser

1. `requestAnimationFrame` measures the elapsed time and calls `sim.advance(elapsed × speed, 64)`, which runs
   that many fixed physics steps (capped so a slow frame cannot spiral).
2. `sim.updateDisplay(smoothing, strainColours, lineMode)` refreshes the `DisplayMesh` buffers.
3. `Viewer.sync` makes `Float32Array` views directly on WebAssembly memory (no copying out of WebAssembly) and
   copies them into the three.js `BufferAttribute`s. The index buffer is replaced only when `surfaceVersion()`
   changes, after tearing or a smoothing change.
4. three.js renders: two meshes share one geometry so the cloth's front and back can have different colours,
   plus soft shadow maps and a physically based fabric material with sheen.

Views into WebAssembly memory become invalid if memory grows, so the viewer creates them right before copying
and never keeps them across calls into the simulation.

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

## Performance notes

- No allocation in the hot path. Integrators own their scratch `State`s, and force evaluation writes into
  caller-provided buffers.
- Structure of arrays: positions and velocities are separate contiguous `std::vector<Vec3>` arrays.
- `Vec3` is header-only, so everything inlines, natively and in WebAssembly.
- The implicit solver is matrix-free: one symmetric 3×3 block per spring, no sparse matrix assembly.
- The module ships as a single ES module with the `.wasm` embedded (`-sSINGLE_FILE`), so there is no extra
  request and no path configuration when hosting.

`npm run smoke` prints the CPU cost of one simulated second per scenario: roughly 20–100 ms for the cloth scenes
in WebAssembly on a laptop.

## Smooth rendering

The simulation mesh is deliberately coarse, because cost grows with particle count and finer meshes need smaller
time steps. For display only, `DisplayMesh` refines it with **Loop subdivision** (`core/Subdivision.h`). The edge
tables and sparse stencil weights are built once per topology, using a hash of the intact triangles, so they are
rebuilt only after tearing or a scene change. Each frame then just maps positions and strain colours through the
stencils. Two levels turn each triangle into 16 and round off silhouettes, folds and torn edges. The level is
capped so the refined mesh stays under about 400k triangles.

## Extending

### Add a scenario

1. Write a `Simulation build(const ScenarioOptions&)` function in `src/core/Scenarios.cpp`. Use `buildCloth`,
   `buildLattice`, `buildRope`, or `ParticleSystem::addParticle/addSpring/addTriangle` directly.
2. Call `useRealWorldForces(sim, fabric, particleMass, seed, refScale)`. It sets gravity, drag and aerodynamics,
   plus a time step that is stable for the resolution.
3. Add colliders with `sim.colliders().push_back(SphereCollider{...})`, `PlaneCollider` (the floor), or `BoxCollider`.
4. Set `sim.hints()`: camera centre and distance, and the variant name shown in the HUD.
5. Register it in `scenarios()` with a key, title, description, variant names, default resolution and, if it
   differs from 4–80, its resolution range. Requests from links and the slider are clamped to that range.

The web app lists scenarios from the core, so it appears in the menu automatically, and the native tests and the
smoke test check it automatically.

### Add a force

Add parameters to `ForceSettings` and accumulate the force inside `ParticleSystem::computeAccelerations`.
The array holds forces until the final loop divides by mass. If the force is stiff, also add its Jacobian to
`ImplicitEuler::step` and `ImplicitEuler::multiply`. Otherwise it is treated explicitly there automatically.
To control it from the page, add a getter and setter to `Sim` in `src/wasm/bindings.cpp`. The TypeScript types
regenerate on the next `npm run wasm`. Then add a control in `web/index.html` and wire it up in `main.ts`.

### Add an integrator

Subclass `Integrator`, implement `name()`, `description()` and `step()`, keep scratch buffers as members, set
`evaluations_` and `iterations_`, and register it in `integratorNames()` and `makeIntegrator()`. Add it to
`Integrators.ConvergenceOrders` with its expected order. The web menu picks it up automatically.

### Add a collider shape

Add a struct to the `Collider` variant in `Colliders.h` and handle it in `findContact` and `signedDistance`.
Expose it in `Sim::colliders()` in the bindings, and give it a mesh in `colliderMesh()` in `web/src/viewer.ts`.

## Testing

| Layer | How |
|---|---|
| Physics core | `ctest --preset release`, or `build/release/run_tests <filter>` for tests whose name contains the filter |
| Memory and UB safety | `ctest --preset sanitize` (ASan + UBSan, including float-cast-overflow) |
| WebAssembly bindings | `npm run smoke` in `web/`: every scenario and variant, buffer validity, picking, grabbing, settings, export |
| TypeScript | `npm run build` type-checks with `strict` before bundling |

| Native test file | What it checks |
|---|---|
| `test_forces.cpp` | vector math, each force in isolation, momentum conservation, energy formulas, wind, aerodynamics |
| `test_integrators.cpp` | convergence orders, exact free fall, energy drift or damping per method, implicit stability, factory names |
| `test_geometry.cpp` | builder topology and rest lengths, normal orientation, every collider's projection and friction |
| `test_simulation.cpp` | pins, driver, grabbing, picking, tearing, self-collision, fixed-step accumulator, explosion detection, determinism |
| `test_subdivision.cpp` | Loop subdivision counts, flatness, partition of unity, boundary rules, orientation, torn meshes |
| `test_display.cpp` | display buffers: sizes, index ranges, unit normals, smoothing cap, topology versioning, strain colours, line modes |
| `test_scenarios.cpp` | every scenario and variant runs stably, pin-style counts, OBJ export |

## Build system

- **C++:** CMake with presets. `release`, `debug` and `sanitize` build the core and native tests in
  `build/<preset>`. `wasm`, configured through `emcmake`, builds `web/src/generated/fabric.mjs` plus its
  TypeScript declarations. `CMakeLists.txt` lists every source file explicitly.
- **Web:** Vite + TypeScript in `web/`. The `npm` scripts call the `wasm` preset first, so `npm run dev` and
  `npm run build` always use the current C++.
